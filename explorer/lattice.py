"""Heading-aware path planning for the real tank footprint (tank_shape).

The frontier planner (planner.py) treats the tank as a dot that can turn anywhere. The real tank
is ~5.5 x 3.4 cm and sweeps a 3.24 cm circle when it turns in place, so in 7 cm corridors it can
only turn where there is room: at junctions, corners and wider spots. This planner searches over
(pivot cell, heading) with three kinds of move:

  - forward one cell along the heading (the whole footprint must clear the walls),
  - backward one cell, only over floor already seen free (the camera can't see behind),
  - turn in place by 45 deg, only where the swing circle clears every known wall.

Headings are multiples of 45 deg in the map frame, which the mapper keeps aligned with the maze
walls, so corridors run along headings 0/90/180/270.

Returns a list of actions [("turn", deg) | ("move", cm)], cm negative = reverse.
"""
import heapq
import os
import math

import cv2
import numpy as np

import tank_shape

N_HEAD = 8
STEP_DEG = 360 / N_HEAD
TURN_COST = 1.5          # per 45 deg turn (cm-equivalent): turning costs time and risks scraping
BACK_COST = 1.6          # per cm reversing (blind, slower to trust)
BESIDE_WALL_BACK_X = 1.0  # extra cost for reversing beside a wall: off - the 'drag' seen live was a
                          # steering bug in drive.straight (fixed 21 Dec), not the wall
UNKNOWN_COST = 3.0       # per cm over floor not yet seen (allowed forward only)
WALL_COST = float(os.environ.get("NANO_WALL_COST", 3.0))   # extra per cm with the side about to touch a wall...
WALL_FALLOFF = 1.5       # ...fading over this many cm of extra room
# Margins between the footprint and mapped walls; negative = the tank may brush the wall. The
# tracks slide along a wall they brush, so the planner allows a little less contact than the
# simulator does (tank_shape.SIDE_SLACK 0.35 / END_SLACK 0.15), keeping 1 mm in reserve.
MARGIN = -0.05           # cm at the front and back
SIDE_MARGIN = -0.25      # cm at the sides
BACK_SEEN_GROW_CM = 1.0   # reversing: floor this close to camera-seen free floor counts as seen
USE_SUSPECT = False      # treat grid.suspect as walls: off, it blocked floor that was really free (21 Dec sim)
UNKNOWN_TURN_COST = 4.0  # extra per 45 deg turn that sweeps over floor not yet seen
TIGHT_EXTRA = 0.5        # a turn with less spare room than this around the swing circle is 'tight'
TIGHT_TURN_COST = 8.0    # per 45 deg in a tight spot: possible only if well centred, so prefer reversing


def _sweep_kernel(k, d, res, margin, sub=9, side_margin=None):
    """Mask of everything the footprint covers while turning in place from heading k by d*45 deg:
    a wedge, much less than the full swing circle, so turns fit where a full spin wouldn't."""
    out = None
    for i in range(sub + 1):
        m = _footprint_kernel(k + d * i / sub, res, margin, side_margin)
        out = m if out is None else np.maximum(out, _pad_to(m, out.shape))
    return out


def _pad_to(m, shape):
    if m.shape == shape:
        return m
    p = (shape[0] - m.shape[0]) // 2
    return np.pad(m, p) if p > 0 else m[-p:shape[0] - p, -p:shape[1] - p]


def _footprint_kernel(k, res, margin, side_margin=None):
    """Mask of the footprint (centred on the pivot) at heading k, in grid cells."""
    a = math.radians(k * STEP_DEG)
    hl, hw = tank_shape.HALF_L + margin, tank_shape.HALF_W + (margin if side_margin is None else side_margin)
    r = int(math.ceil((tank_shape.SWING_R + margin) / res)) + 1      # same size for every heading
    ys, xs = np.mgrid[-r:r + 1, -r:r + 1]
    # cell offsets -> world offsets (x right, y up; rows grow downward)
    wx, wy = xs * res, -ys * res
    fx, fy = math.sin(a), math.cos(a)
    along = wx * fx + wy * fy
    side = wx * fy - wy * fx
    return ((np.abs(along) <= hl) & (np.abs(side) <= hw)).astype(np.uint8)


class LatticePlanner:
    def __init__(self, grid, crop_margin_cm=12.0, margin=MARGIN, side_margin=SIDE_MARGIN, pose=None):
        self.g = grid
        res = grid.res
        occ = grid.occupied_mask()
        seen = (grid.seen_from > 0) | occ
        ys, xs = np.nonzero(seen)
        n = grid.n
        if len(xs):
            m = int(crop_margin_cm / res)
            self.r0, self.r1 = max(0, ys.min() - m), min(n, ys.max() + m + 1)
            self.c0, self.c1 = max(0, xs.min() - m), min(n, xs.max() + m + 1)
        else:
            self.r0, self.c0, self.r1, self.c1 = 0, 0, n, n
        o = occ[self.r0:self.r1, self.c0:self.c1].astype(np.uint8)
        if hasattr(grid, "outside_mask"):
            # outside the maze (seen as open room): never plan through it
            o = o | grid.outside_mask()[self.r0:self.r1, self.c0:self.c1].astype(np.uint8)
        if pose is not None:
            # nothing under the tank's own body can be a wall: wall marks there are noise (scattered
            # hits, approximate bump marks), and a plan that starts 'inside a wall' can never leave
            px, py = tank_shape.pivot(pose)
            c_, r_ = grid.cell(px, py)
            r_, c_ = int(round(r_)) - self.r0, int(round(c_)) - self.c0
            body = _footprint_kernel(pose[2] / STEP_DEG, res, 0.0, 0.0)
            h = body.shape[0] // 2
            r0_, c0_ = max(0, r_ - h), max(0, c_ - h)
            r1_, c1_ = min(o.shape[0], r_ + h + 1), min(o.shape[1], c_ + h + 1)
            if r1_ > r0_ and c1_ > c0_:
                kb = body[r0_ - (r_ - h):r1_ - (r_ - h), c0_ - (c_ - h):c1_ - (c_ - h)]
                o[r0_:r1_, c0_:c1_][kb > 0] = 0
        # walls seen too close to place (grid.suspect), where the floor is still unknown, block too
        sus = getattr(grid, "suspect", None) if USE_SUSPECT else None
        if sus is not None:
            o = o | ((sus[self.r0:self.r1, self.c0:self.c1] > 0) & ~grid.free_mask()[self.r0:self.r1, self.c0:self.c1]
                     & ~(grid.seen_from[self.r0:self.r1, self.c0:self.c1] > 0)).astype(np.uint8)
        self.free = grid.free_mask()[self.r0:self.r1, self.c0:self.c1]
        cs = getattr(grid, "cam_seen_free", None)
        self.cam_free = (cs[self.r0:self.r1, self.c0:self.c1] & self.free) if cs is not None else self.free
        self.known = seen[self.r0:self.r1, self.c0:self.c1]
        # configuration-space obstacles per heading: pivot cells where the footprint hits a wall
        self.blocked = [cv2.dilate(o, _footprint_kernel(k, res, margin, side_margin)) > 0 for k in range(N_HEAD)]
        swing = math.hypot(tank_shape.HALF_L + margin, tank_shape.HALF_W + side_margin)
        dist = cv2.distanceTransform((o == 0).astype(np.uint8), cv2.DIST_L2, 5) * res
        # keep off the walls: extra cost per cm rising as the pivot nears a wall, so routes run down
        # the middle of corridors (shortest paths hugged walls, and pressed against a wall nearly every
        # turn was blocked - sim_hard seed 4, 21 Dec)
        self.wall_cost = WALL_COST * np.exp(-np.maximum(0.0, dist - (tank_shape.HALF_W + 0.5)) / WALL_FALLOFF)
        self.can_spin = dist >= swing                          # room for a full spin (look-around)
        # a 45 deg turn is allowed where the wedge it sweeps is on seen-free floor
        # Walls block a turn. Unknown floor doesn't (at a corridor end the side openings stay unknown
        # until the tank turns to look), but costs more: it may hide a wall the camera never saw.
        # A turn that then hits one is remembered and not tried again (explore.no_turns).
        unk = (~self.free & (o == 0)).astype(np.uint8)
        self.turn_blocked, self.turn_unknown = {}, {}
        for k in range(N_HEAD):
            for d in (1, -1):
                kern = _sweep_kernel(k, d, res, margin, side_margin=side_margin)
                self.turn_blocked[(k, d)] = cv2.dilate(o, kern) > 0
                self.turn_unknown[(k, d)] = cv2.dilate(unk, kern) > 0
        self.tight = dist < swing + TIGHT_EXTRA
        # reversing with a side against a wall drags that track and swings the tank (live 21 Dec:
        # 57 deg over 9 cm): costs BESIDE_WALL_BACK_X more where the pivot is that close to a wall
        self.beside_wall = dist < tank_shape.HALF_W + 0.6
        self.res = res

    # --- coordinates -------------------------------------------------------------------------
    def cell(self, x, y):
        c, r = self.g.cell(x, y)
        return int(round(r)) - self.r0, int(round(c)) - self.c0

    def world(self, r, c):
        return self.g.world(c + self.c0, r + self.r0)

    def inside(self, r, c):
        return 0 <= r < self.blocked[0].shape[0] and 0 <= c < self.blocked[0].shape[1]

    def turn_ok(self, pose, deg):
        """Does a turn in place of deg (in 45 deg steps from the nearest lattice heading) clear the
        mapped walls, including the wedge it sweeps?"""
        r, c = self.cell(*tank_shape.pivot(pose))
        if not self.inside(r, c):
            return False
        k = int(round(pose[2] / STEP_DEG)) % N_HEAD
        d = 1 if deg > 0 else -1
        for _ in range(max(1, int(round(abs(deg) / STEP_DEG)))):
            if self.turn_blocked[(k, d)][r, c]:
                return False
            k = (k + d) % N_HEAD
        return True

    def spin_ok(self, pose):
        """Can the tank turn in place at this camera pose without its corners touching a wall?"""
        r, c = self.cell(*tank_shape.pivot(pose))
        return self.inside(r, c) and bool(self.can_spin[r, c])

    # --- search ------------------------------------------------------------------------------
    def plan_to_mask(self, pose, goal_mask, max_expand=80000, no_turns=(), back_track=None):
        """Cheapest plan to put the pivot on any cell of goal_mask (full-grid bool array).
        Returns (actions, (x, y) of the cell reached) or (None, None)."""
        # goal_mask: (n, n) = any heading, or (8, n, n) = per heading (arrive facing a given way)
        gm = goal_mask[..., self.r0:self.r1, self.c0:self.c1]
        if not gm.any():
            return None, None
        return self.plan(pose, None, max_expand=max_expand, no_turns=no_turns, goal_cells_mask=gm, back_track=back_track)

    def plan(self, pose, goal, goal_r_cm=3.0, max_expand=80000, no_turns=(), goal_heading=None, goal_cells_mask=None,
             back_track=None):
        """back_track: pivot points (x, y, heading) the tank drove through FORWARD since its last real
        turn. Reversing is allowed only back onto them at the same heading: that ground is known clear
        because the tank was just there. (Floor merely marked free behind the tank was never seen - the
        camera looks forward - and a reverse into it bumped a wall live, 21 Dec.) None = old rule."""
        """A* from a camera pose (x, y, heading) to within goal_r of goal (x, y): the pivot gets
        there. Returns a list of actions, or None."""
        px, py = tank_shape.pivot(pose)
        r, c = self.cell(px, py)
        if not self.inside(r, c):
            return (None, None) if goal_cells_mask is not None else None
        k0 = int(round(pose[2] / STEP_DEG)) % N_HEAD
        if goal_cells_mask is not None:
            gr = gc = None
        else:
            gr, gc = self.cell(*goal)
        goal_cells = goal_r_cm / self.res
        steps = [(-int(round(math.cos(math.radians(k * STEP_DEG)))),       # row step (rows grow downward)
                  int(round(math.sin(math.radians(k * STEP_DEG))))) for k in range(N_HEAD)]

        def h(rr, cc):
            return 0.0 if gr is None else math.hypot(rr - gr, cc - gc) * self.res

        banned = set()                                  # (row, col, heading, dir) turns found blocked live
        for bx, by, bk, bd in no_turns:
            br_, bc_ = self.cell(bx, by)
            rad = int(round(1.0 / self.res))
            for dr_ in range(-rad, rad + 1):
                for dc_ in range(-rad, rad + 1):
                    banned.add((br_ + dr_, bc_ + dc_, bk, bd))
        back_ok = None
        if back_track is not None:
            # also floor the camera has seen free, with the tank's whole footprint on it - never floor
            # only assumed free (the footprint area at the start, which bumped a wall live)
            if not hasattr(self, "back_seen"):
                # the strip along a wall is never marked camera-seen (the seen floor stops just short
                # of the wall), so a footprint beside a wall always failed: pressed against a side
                # wall the tank could not reverse in any new heading to re-centre (sim_hard seed 19,
                # 21 Dec: quit at a dead end after 29 s). Floor within BACK_SEEN_GROW_CM of seen floor counts.
                rad = max(1, int(round(BACK_SEEN_GROW_CM / self.res)))
                grow = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * rad + 1, 2 * rad + 1))
                notcam = (cv2.dilate(self.cam_free.astype(np.uint8), grow) == 0).astype(np.uint8)
                self.back_seen = [cv2.dilate(notcam, _footprint_kernel(kk, self.res, 0.0, 0.0)) == 0
                                  for kk in range(N_HEAD)]
            back_ok = np.zeros((N_HEAD,) + self.blocked[0].shape, bool)
            rad = max(1, int(round(0.75 / self.res)))
            for bx, by, bh in back_track:
                br_, bc_ = self.cell(bx, by)
                kk = int(round(bh / STEP_DEG)) % N_HEAD
                if self.inside(br_, bc_):
                    back_ok[kk, max(0, br_ - rad):br_ + rad + 1, max(0, bc_ - rad):bc_ + rad + 1] = True
        start = (r, c, k0)
        g_cost = {start: 0.0}
        prev = {}
        heap = [(h(r, c), 0.0, start)]
        expanded = 0
        end = None
        while heap and expanded < max_expand:
            _, gcur, s = heapq.heappop(heap)
            if gcur > g_cost.get(s, 1e18) + 1e-9:
                continue
            expanded += 1
            rr, cc, k = s
            if goal_cells_mask is None:
                at_goal = math.hypot(rr - gr, cc - gc) <= goal_cells
            elif goal_cells_mask.ndim == 3:
                at_goal = bool(goal_cells_mask[k, rr, cc])
            else:
                at_goal = bool(goal_cells_mask[rr, cc])
            if at_goal and (goal_heading is None or k == goal_heading % N_HEAD):
                end = s
                break
            dr, dc = steps[k]
            step_cm = self.res * math.hypot(dr, dc)
            nxt = []
            # forward
            fr, fc = rr + dr, cc + dc
            if self.inside(fr, fc) and not self.blocked[k][fr, fc]:
                cost = step_cm * ((1.0 if self.free[fr, fc] else UNKNOWN_COST) + self.wall_cost[fr, fc])
                nxt.append(((fr, fc, k), cost, ("move", step_cm)))
            # backward, only over seen-free floor
            br, bc = rr - dr, cc - dc
            if self.inside(br, bc) and not self.blocked[k][br, bc] and self.free[br, bc] and \
                    (back_ok is None or back_ok[k, br, bc] or self.back_seen[k][br, bc]):
                cost = step_cm * (BACK_COST * (BESIDE_WALL_BACK_X if self.beside_wall[rr, cc] else 1.0)
                                  + self.wall_cost[br, bc])
                nxt.append(((br, bc, k), cost, ("move", -step_cm)))
            # turn in place by 45 deg, where the wedge the footprint sweeps is on seen-free floor
            if True:
                for d in (1, -1):
                    nk = (k + d) % N_HEAD
                    if not self.turn_blocked[(k, d)][rr, cc] and (rr, cc, k, d) not in banned:
                        cost = TIGHT_TURN_COST if self.tight[rr, cc] else TURN_COST
                        if self.turn_unknown[(k, d)][rr, cc]:
                            cost += UNKNOWN_TURN_COST
                        nxt.append(((rr, cc, nk), cost, ("turn", d * STEP_DEG)))
            for ns, cost, act in nxt:
                ng = gcur + cost
                if ng < g_cost.get(ns, 1e18) - 1e-9:
                    g_cost[ns] = ng
                    prev[ns] = (s, act)
                    heapq.heappush(heap, (ng + h(ns[0], ns[1]), ng, ns))
        if end is None:
            return (None, None) if goal_cells_mask is not None else None
        acts = []
        s = end
        while s in prev:
            s, act = prev[s]
            acts.append(act)
        acts.reverse()
        # first: line up from the actual heading to the lattice heading (a small turn, < 22.5 deg)
        align = (k0 * STEP_DEG - pose[2] + 180) % 360 - 180
        out = [("turn", align)] if abs(align) > 2.0 else []
        for kind, v in acts:                            # merge runs of the same kind
            if out and out[-1][0] == kind and (kind == "turn" or (out[-1][1] > 0) == (v > 0)):
                out[-1] = (kind, out[-1][1] + v)
            else:
                out.append((kind, v))
        out = [(k, round(v, 2)) for k, v in out if abs(v) > 1e-6]
        if goal_cells_mask is not None:
            return out, self.world(end[0], end[1])
        return out
