"""Path planning on the occupancy grid and frontier selection.

- Walls are inflated by the tank's half-width plus a margin, so planned paths keep clear.
- Paths run only through cells seen as free (never through unknown space).
- A frontier is free floor next to unknown space. Unconfirmed walls (seen only once) also count
  as unknown, because a wall seen once from one angle may hide a gap (the T1 lesson).
"""
import heapq
import math

import cv2
import numpy as np

CONFIRMED_WALL = 1.5      # log-odds: at least two separate sightings
TANK_HALF_WIDTH = 1.8     # cm: planning clearance (tank ~4 cm wide; the driver's wall stop covers the rest)
MARGIN = 0.0              # cm
UNKNOWN_COST = 4.0        # unseen cells may be crossed, but cost more than seen floor


def walls(grid, close_cm=1.0):
    """Occupied cells with small holes closed: walls are drawn as thin, dotted lines, and the
    gaps between dots must not count as openings."""
    occ = grid.occupied_mask().astype(np.uint8)
    k = max(1, int(round(close_cm / grid.res))) * 2 + 1
    return cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8)) > 0


def inflated_obstacles(grid, radius_cm=None):
    radius_cm = TANK_HALF_WIDTH + MARGIN if radius_cm is None else radius_cm
    occ = grid.occupied_mask().astype(np.uint8)     # raw walls: closing holes here would narrow real gaps
    r = max(1, int(round(radius_cm / grid.res)))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    return cv2.dilate(occ, k) > 0


def traversable(grid, allow_unknown=False, radius_cm=None):
    """Away from walls, and free (or, with allow_unknown, not yet seen)."""
    ok = grid.free_mask()
    if allow_unknown:
        ok = ok | (np.abs(grid.logodds) <= 0.6)
    return ok & ~inflated_obstacles(grid, radius_cm)


def cost_map(grid, wall_cost=6.0, wall_falloff_cm=1.0, radius_cm=None):
    """Per-cell step cost: 1 on seen floor, UNKNOWN_COST on unseen cells, inf near walls, plus an
    extra cost that rises toward walls so paths run down the middle of corridors and gaps."""
    cost = np.where(grid.free_mask(), 1.0, UNKNOWN_COST).astype(np.float32)
    occ = grid.occupied_mask().astype(np.uint8)
    if occ.any():
        dist = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) * grid.res        # cm to nearest wall
        r = TANK_HALF_WIDTH + MARGIN if radius_cm is None else radius_cm
        beyond = np.maximum(0.0, dist - r)
        cost += wall_cost * np.exp(-beyond / wall_falloff_cm)
    cost[~traversable(grid, allow_unknown=True, radius_cm=radius_cm)] = np.inf
    cost[outside_zone(grid)] = np.inf          # never plan out of the maze
    return cost


def outside_zone(grid, margin_cm=2.0):
    out = grid.outside_mask().astype(np.uint8) if hasattr(grid, "outside_mask") else None
    if out is None or not out.any():
        return np.zeros(grid.logodds.shape, bool)
    k = int(margin_cm / grid.res) * 2 + 1
    return cv2.dilate(out, np.ones((k, k), np.uint8)) > 0


def frontier_cells(grid, min_unknown_cm2=6.0):
    """Free cells next to a real patch of unknown space.

    Small enclosed unknown patches don't count: the strip under the camera that it can never see
    (it sees nothing closer than ~7.5 cm) and slivers along walls would otherwise pull the tank
    back and forth for nothing.
    """
    free = grid.free_mask().astype(np.uint8)
    # Unseen = never covered by any scan. (Using 'evidence near zero' let noisy, already-seen cells
    # flip back to unknown, which recreated frontiers in visited places and pulled the tank back.)
    # ...but a cell glimpsed only once or twice with weak evidence is still worth a look: treating it
    # as seen made gaps seen at a glance (like T1) into dead ends. Seen 3+ times = settled.
    unknown = ((grid.seen_from == 0) | ((np.abs(grid.logodds) <= 0.6) & (grid.seen_from < 3))).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(unknown, connectivity=4)
    big = np.zeros_like(unknown)
    min_cells = min_unknown_cm2 / grid.res ** 2
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] >= min_cells:
            big[labels == i] = 1
    near_unknown = cv2.dilate(big, np.ones((3, 3), np.uint8)) > 0
    return (free > 0) & near_unknown


def frontier_targets(grid, min_cells=4):
    """Groups frontier cells; returns [(col, row, size)] with the goal cell inside traversable space."""
    fr = (frontier_cells(grid) & ~outside_zone(grid)).astype(np.uint8)
    trav = traversable(grid)
    occ = grid.occupied_mask().astype(np.uint8)
    wall_dist = cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) if occ.any() else np.full(occ.shape, 1e3, np.float32)
    n, labels, stats, cents = cv2.connectedComponentsWithStats(fr, connectivity=8)
    out = []
    for i in range(1, n):
        size = int(stats[i, cv2.CC_STAT_AREA])
        if size < min_cells:
            continue
        cells = np.argwhere((labels == i) & trav)
        if len(cells) == 0:
            # the frontier itself hugs a wall: aim for the nearest traversable cell within ~3 cm
            ys, xs = np.nonzero(labels == i)
            cy, cx = int(np.mean(ys)), int(np.mean(xs))
            r = int(3 / grid.res)
            win = trav[max(0, cy - r):cy + r + 1, max(0, cx - r):cx + r + 1]
            cand = np.argwhere(win)
            if len(cand) == 0:
                continue
            cy0, cx0 = max(0, cy - r), max(0, cx - r)
            d = np.hypot(cand[:, 0] + cy0 - cy, cand[:, 1] + cx0 - cx)
            gy, gx = cand[np.argmin(d)] + (cy0, cx0)
        else:
            # the frontier cell farthest from known walls: paths aimed there stay clear of corners
            gy, gx = cells[np.argmax(wall_dist[cells[:, 0], cells[:, 1]])]
        out.append((int(gx), int(gy), size))
    return out


def astar(cost, start, goal):
    """8-connected A* on a cost grid (inf = blocked). start/goal = (col, row). Returns cells or None."""
    h, w = cost.shape
    sx, sy = start
    gx, gy = goal
    if not (0 <= gx < w and 0 <= gy < h) or not np.isfinite(cost[gy, gx]):
        return None
    cost = cost.copy()
    blk = cost[max(0, sy - 3):sy + 4, max(0, sx - 3):sx + 4]
    blk[~np.isfinite(blk)] = 1.0                                  # the tank stands here
    openq = [(0.0, 0.0, (sx, sy))]
    came = {(sx, sy): None}
    best = {(sx, sy): 0.0}
    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    while openq:
        _, g, cur = heapq.heappop(openq)
        if cur == (gx, gy):
            path = []
            while cur is not None:
                path.append(cur)
                cur = came[cur]
            return path[::-1]
        if g > best.get(cur, math.inf):
            continue
        cx, cy = cur
        for dx, dy, c in steps:
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < w and 0 <= ny < h and np.isfinite(cost[ny, nx]):
                ng = g + c * float(cost[ny, nx])
                if ng < best.get((nx, ny), math.inf):
                    best[(nx, ny)] = ng
                    came[(nx, ny)] = cur
                    heapq.heappush(openq, (ng + math.hypot(gx - nx, gy - ny), ng, (nx, ny)))
    return None


def simplify(path, trav, max_seg_cells=40):
    """Keeps only the corner points where a straight line would cross non-traversable cells."""
    if not path:
        return []
    out = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = min(len(path) - 1, i + max_seg_cells)
        while j > i + 1 and not _line_clear(trav, path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


def _line_clear(trav, a, b):
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
    xs = np.linspace(a[0], b[0], n).round().astype(int)
    ys = np.linspace(a[1], b[1], n).round().astype(int)
    return bool(trav[ys, xs].all())


MIN_GAIN_CM2 = 12.0      # a frontier must border at least this much unseen floor area to be worth a trip


def expected_gain(grid, wx, wy, radius_cm=8.0, outside=None):
    """Unseen area (cm^2) within radius of a frontier goal, excluding walls and the outside zone."""
    c, r = (int(round(v)) for v in grid.cell(wx, wy))
    k = int(radius_cm / grid.res)
    r0, r1, c0, c1 = max(0, r - k), min(grid.n, r + k + 1), max(0, c - k), min(grid.n, c + k + 1)
    unknown = (grid.seen_from[r0:r1, c0:c1] == 0) | \
        ((np.abs(grid.logodds[r0:r1, c0:c1]) <= 0.6) & (grid.seen_from[r0:r1, c0:c1] < 3))
    if outside is None:
        outside = outside_zone(grid)
    unknown &= ~outside[r0:r1, c0:c1]
    yy, xx = np.mgrid[r0:r1, c0:c1]
    unknown &= (yy - r) ** 2 + (xx - c) ** 2 <= k * k
    return float(unknown.sum()) * grid.res ** 2


SQUEEZE_RADII = (TANK_HALF_WIDTH + MARGIN, 1.4, 1.0)   # normal clearance, then squeeze through tight gaps


def plan_to_frontier(grid, pose, blacklist=(), min_cells=8, turn_weight=0.04, y_min=None, route=None, prefer=None):
    """Plans with normal clearance; if nothing is reachable, retries with less (squeeze mode)."""
    for radius in SQUEEZE_RADII:
        wps, target = _plan(grid, pose, blacklist, min_cells, turn_weight, radius, y_min, route, prefer)
        if wps is not None:
            return wps, target
    return None, None


def _plan(grid, pose, blacklist, min_cells, turn_weight, radius, y_min=None, route=None, prefer=None):
    """Picks the frontier with the best (size / path length) and returns (waypoints_world, target) or (None, None)."""
    trav = traversable(grid, allow_unknown=True, radius_cm=radius)
    cost = cost_map(grid, radius_cm=radius)
    out_zone = outside_zone(grid)
    if y_min is not None:
        # boundary: nothing behind the start line (the maze entrance) may be planned through or targeted
        row_limit = int((grid.y1 - min(y_min, pose[1] - 4.0)) / grid.res)   # never fence in the tank itself
        cost[max(0, row_limit):, :] = np.inf
    sx, sy = (int(round(v)) for v in grid.cell(pose[0], pose[1]))
    best = None
    for gx, gy, size in frontier_targets(grid, min_cells):
        wx, wy = grid.world(gx, gy)
        gain = expected_gain(grid, wx, wy, outside=out_zone)
        if gain < MIN_GAIN_CM2:
            continue                                # a sliver along a wall or a drift hole: nothing new to see
        if y_min is not None and wy < y_min:
            continue
        if any(math.hypot(wx - bx, wy - by) < 3.0 for bx, by in blacklist):
            continue
        straight = math.hypot(gx - sx, gy - sy) * grid.res
        if straight < 1.5:
            continue                                # already standing on it
        path = astar(cost, (sx, sy), (gx, gy))
        if path is None:
            continue
        length = len(path) * grid.res
        # prefer big frontiers that are close and need little turning (every big turn adds heading error)
        first = path[min(len(path) - 1, int(3 / grid.res))]
        fx, fy = grid.world(*first)
        turn = abs((math.degrees(math.atan2(fx - pose[0], fy - pose[1])) - pose[2] + 180) % 360 - 180)
        # value = how much unseen area it should reveal; cost = path length, turning, and having been
        # there already (the route passing close by means the camera has looked from there)
        visits = 0 if not route else sum(1 for rx, ry, _ in route[::3] if math.hypot(rx - wx, ry - wy) < 5.0)
        score = gain ** 0.5 / (length + 5.0) / (1.0 + turn_weight * turn) / (1.0 + 0.15 * visits)
        if prefer is not None and math.hypot(wx - prefer[0], wy - prefer[1]) < 4.0:
            score *= 3.0                              # stick with the current target: no swinging between two
        if best is None or score > best[0]:
            best = (score, path, (wx, wy))
    if best is None:
        return None, None
    wps = [grid.world(c, r) for c, r in simplify(best[1], trav)[1:]]
    return wps, best[2]
