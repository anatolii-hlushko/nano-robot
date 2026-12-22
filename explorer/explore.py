"""Autonomous frontier exploration.

Loop: look around (360 deg in steps) -> pick the best reachable frontier -> drive the planned
waypoints (re-planning as the map grows) -> look around there -> repeat, until no reachable
frontier is left, the target is found, or the battery budget runs out.

The robot can be the real tank (drive.Driver) or the simulator (sim.SimRobot); both offer
.mapper, .pose, .turn(deg) and .straight(cm). A detector callback can stop the search when the
target is seen.
"""
import math
import time

import cv2
import numpy as np

from drive import angle_diff, looking_out
from planner import plan_to_frontier
from lattice import LatticePlanner
import tank_shape


# Arrive at unexplored spots with the camera facing them (else: just get to them, any heading, and
# turn to face them there). Off: in simulation (21 Dec, 24 runs) it found Luigi far less often -
# 1/12 and 4/12 vs 4/12 and 10/12 - the facing routes were longer and turn-heavy in narrow mazes.
ARRIVE_FACING = False
MAX_BLIND_REVERSE = 1.5       # cm: the most a last-resort plan may reverse onto never-seen floor
HOLD_TOL_DEG = 2.0       # straight moves: re-align to the lattice heading when off by more
HOLD_CHUNK_CM = 10.0     # ...before the move and every this many cm along it


class Explorer:
    def __init__(self, robot, time_budget_s=780.0, look_step_deg=45, log=print, clock=time.time, y_min=None,
                 use_lattice=True):
        # use_lattice: drive with the heading-aware planner (lattice.py), which knows the tank's real
        # footprint and turns only where it fits; else the old point-tank waypoint driving
        self.use_lattice = use_lattice
        self.no_turns = []            # (pivot x, y, heading index, direction) of turns blocked live
        self.relooks = 0              # 'look again' rounds when almost nothing is mapped
        self.reactive = 0             # camera-guided moves when the map has nothing reachable
        self.max_reactive = 12
        self.false_stops = 0          # 'wall ahead' stops that a second look showed were false
        self.blind_reverses = 0       # last-resort plans that reverse a little onto never-seen floor
        self.climbs_in_row = 0        # consecutive climbing turns (3 in a row = a real failure)
        self._gentle_reverse = False
        self.back_track = []          # (pivot x, y, heading) driven over forward: the only ground it may reverse onto
        self.y_min = y_min            # boundary: never plan behind this line (cm, map y)
        self.robot = robot
        self.budget = time_budget_s
        self.look_step = look_step_deg
        self.log = log
        self.clock = clock
        self.t0 = clock()
        self.blacklist = []           # frontier targets that could not be reached (twice)
        self.failures = []            # (x, y) of failed attempts
        self.found = None             # detection that ended the search
        self.status = "starting"
        self.clear_behind = 0.0       # cm of its own straight track behind the tank: safe to reverse into
        self.current_target = None    # kept until reached or failed, so the tank doesn't swing between targets
        self.retries = 0
        # fresh-slate rounds: while battery lasts (time_left > 15%). A fixed 4 were all used within
        # 82 s at one dead end, quitting with 89% of the battery left (sim_hard seed 19, 21 Dec).
        self.max_retries = 1000
        self.legs = 0
        self.last_driven = 0.0
        self.contacts = 0             # walls found by touch
        self.edges = 0                # times it refused to drive out of the maze
        self.outside_targets = []     # frontiers found to lie out of the maze (kept through retries)
        self.visited_targets = []     # frontiers already reached and looked at (kept through retries)

    # --- helpers -----------------------------------------------------------------------------
    def time_left(self):
        return self.budget - (self.clock() - self.t0)

    def _check_found(self):
        det = getattr(self.robot, "detection", None)
        if det and not self.found:
            self.found = det
            self.log(f"target seen: {det}")
        return self.found is not None

    def approach(self, stop_at_cm=10.0, photo_fn=None):
        """Turns toward the sighting and drives up to ~stop_at_cm from it; then takes the photo via
        photo_fn (the caller's function that grabs a sharp, still frame and confirms it)."""
        det = self.found
        if not det:
            return None
        if abs(det.get("bearing_deg", 0)) > 3:
            self.robot.turn(det["bearing_deg"])
        gap = det.get("dist_cm", stop_at_cm) - stop_at_cm
        if gap > 1.0:
            self.robot.straight(gap, min_gap=stop_at_cm - 2)
        return photo_fn() if photo_fn else None

    def clearance(self):
        """Distance (cm) from the tank to the nearest known wall in the map."""
        g = self.robot.mapper.grid
        occ = g.occupied_mask()
        if not occ.any():
            return 99.0
        c, r = (int(round(v)) for v in g.cell(*self.robot.pose[:2]))
        ys, xs = np.nonzero(occ)
        return float(np.min(np.hypot(xs - c, ys - r))) * g.res

    def in_corridor(self, side_deg=18, near_cm=10.0):
        """True when the current view shows walls close on both sides (range 0 = closer than the
        camera can see). The map can't tell: walls right beside the tank are never seen."""
        scan = getattr(self.robot.mapper, "last_scan", []) or []
        left = [r for b, r, hit in scan if hit and b < -side_deg]
        right = [r for b, r, hit in scan if hit and b > side_deg]
        return bool(left and right and min(left) < near_cm and min(right) < near_cm)

    def look_around(self, steps=None, min_clearance=5.0, force=False):
        """Full turn in steps, but only where there's room. The camera sees nothing closer than
        ~7.5 cm, so spinning in a narrow corridor sees no walls and only adds heading drift."""
        if self.use_lattice:
            lp = LatticePlanner(self.robot.mapper.grid, pose=self.robot.pose)
            r, c = lp.cell(*tank_shape.pivot(self.robot.pose))
            if not lp.inside(r, c) or lp.tight[r, c]:
                return False              # no room to swing the tank round here (even if forced)
        elif not force and (self.in_corridor() or self.clearance() < min_clearance):
            return False
        steps = steps or int(360 / self.look_step)
        for _ in range(steps):
            if self._check_found() or self.time_left() <= 0:
                break
            if self.robot.turn(self.look_step)[1] in ("blocked", "climbing"):
                break
        return True

    def _nudge_away(self, deg=12):
        """After touching a wall, turn a little toward the side with more room before re-planning."""
        scan = getattr(self.robot.mapper, "last_scan", []) or []
        left = [r if r > 0 else 0.5 for b, r, hit in scan if hit and b < -10]
        right = [r if r > 0 else 0.5 for b, r, hit in scan if hit and b > 10]
        if not left and not right:
            return
        l = min(left) if left else 99.0
        r = min(right) if right else 99.0
        self.robot.turn(deg if r > l else -deg)

    def _turn(self, deg):
        self.robot.turn(deg)
        if abs(deg) > 20:
            self.clear_behind = 0.0       # after a real turn, what's behind is a new, unseen direction

    def open_side(self, radius_cm=12.0):
        """+1 if the map shows more free floor to the right, -1 if to the left (sectors 30-120 deg)."""
        g = self.robot.mapper.grid
        x, y, h = self.robot.pose
        free = g.free_mask()
        score = {1: 0, -1: 0}
        for side in (1, -1):
            for ang in range(30, 121, 10):
                a = math.radians(h + side * ang)
                for r in np.arange(2.0, radius_cm, 1.0):
                    c, rw = (int(v) for v in g.cell(x + r * math.sin(a), y + r * math.cos(a)))
                    if 0 <= c < g.n and 0 <= rw < g.n:
                        if g.occupied_mask()[rw, c]:
                            break
                        score[side] += bool(free[rw, c])
        return 1 if score[1] >= score[-1] else -1

    def unstick(self, max_back_cm=2.0, turn_deg=30):
        """Nose against a wall it can no longer see past: back up only along its own track (the
        camera can't see behind, and a blind reverse could push into a wall), then turn toward the
        side with more open floor in the map before re-planning."""
        back = min(max_back_cm, 0.8 * self.clear_behind)
        if back >= 0.5:
            self.robot.straight(-back)
            self.clear_behind -= back
        if self.use_lattice:
            return                        # the heading-aware re-plan finds the way (a blind turn may catch a wall)
        self._turn(self.open_side() * turn_deg)

    def sweep(self, half_deg=20):
        """Small left-right look: widens the view without a full spin."""
        for a in (-half_deg, 2 * half_deg, -half_deg):
            if self._check_found():
                return
            if self.robot.turn(a)[1] in ("blocked", "climbing"):
                return

    def goto(self, wx, wy, min_gap=4.0):
        x, y, h = self.robot.pose
        dist = math.hypot(wx - x, wy - y)
        if dist < 0.8:
            return True, "there"
        bearing = math.degrees(math.atan2(wx - x, wy - y))     # clockwise from +y
        turn = angle_diff(bearing, h)
        if abs(turn) > 4:
            self._turn(turn)
        mapper = self.robot.mapper
        if looking_out(getattr(mapper, "last_scan", None), getattr(mapper, "maze_size_cm", 35.0)):
            # facing out of the maze (the opening, or a heading error made the plan point outside):
            # never drive this way, whatever the map says
            self.last_driven = 0.0
            return False, "maze edge"
        driven, reason = self.robot.straight(dist, min_gap=min_gap)
        self.last_driven = driven
        self.clear_behind += driven if reason != "climbing" else 0.0
        return reason == "distance reached", reason

    def _mark_sweep(self, px, py, k, d):
        """A turn was blocked: something is inside the wedge its footprint would sweep. Not on floor
        the camera has seen free - so mark the rest of the wedge as touched wall (grid.contacts).
        Walls in the camera's blind zone (< ~8 cm) are never mapped otherwise, and plans kept turning
        into them (sim_hard, 21 Dec)."""
        from lattice import _footprint_kernel, _sweep_kernel
        g = self.robot.mapper.grid
        ker = _sweep_kernel(k, d, g.res, 0.0, side_margin=0.0)
        h = ker.shape[0] // 2
        c, r = (int(round(v)) for v in g.cell(px, py))
        r0, c0 = r - h, c - h
        if r0 < 0 or c0 < 0 or r0 + ker.shape[0] > g.n or c0 + ker.shape[1] > g.n:
            return
        seen = g.cam_seen_free[r0:r0 + ker.shape[0], c0:c0 + ker.shape[1]] if hasattr(g, "cam_seen_free") else 0
        # keep the tank's own current footprint clear (it is standing there)
        body = _footprint_kernel(k, g.res, 0.0, 0.0)
        mark = (ker > 0) & ~(seen > 0) & ~(body > 0)
        g.contacts[r0:r0 + ker.shape[0], c0:c0 + ker.shape[1]] |= mark

    def _mark_edge(self, front=True, gap_cm=0.2):
        """A move was blocked at once: a wall touches the tank's front (or back) edge, where the
        camera can't see (too close, or behind). Draw that edge into the map as a wall."""
        g = self.robot.mapper.grid
        px, py = tank_shape.pivot(self.robot.pose)
        a = math.radians(self.robot.pose[2])
        fx, fy, rx, ry = math.sin(a), math.cos(a), math.cos(a), -math.sin(a)
        d = (tank_shape.HALF_L + gap_cm) * (1 if front else -1)
        for s in np.arange(-tank_shape.HALF_W, tank_shape.HALF_W + 0.01, 0.25):
            c, r = (int(round(v)) for v in g.cell(px + fx * d + rx * s, py + fy * d + ry * s))
            if 0 <= c < g.n and 0 <= r < g.n:
                g.contacts[r, c] = True

    def _reactive_step(self, drive_cm=8.0):
        """Turn toward the longest stretch of open floor in the current view and drive a little;
        if all is too close to see, turn 45 deg (the other way if blocked)."""
        scan = getattr(self.robot.mapper, "last_scan", []) or []
        open_rays = [(r if hit else 60.0, b) for b, r, hit in scan if (not hit) or r > 0]
        if open_rays:
            rng, bearing = max(open_rays)
            if rng > 6.0:
                if abs(bearing) > 4:
                    if self.robot.turn(bearing)[1] in ("blocked", "climbing"):
                        return
                self.robot.straight(min(drive_cm, rng - 4.0), min_gap=3.0)
                return
        d = 45.0 if self.reactive % 2 else -45.0
        if self.robot.turn(d)[1] in ("blocked", "climbing") and \
                self.robot.turn(-d)[1] in ("blocked", "climbing"):
            # wedged both ways: back off 1 cm (slowly, along its own track if it has one), so the next
            # try turns from a different spot - turning again on the spot fails the same way
            back = min(1.0, self.clear_behind) if self.clear_behind >= 0.5 else 1.0
            driven, _ = self.robot.straight(-back, min_gap=1.5, speed=40, timeout=3.0)
            self.clear_behind = max(0.0, self.clear_behind - driven)

    def face_unknown(self, target, radius_cm=12.0):
        """Turns (a multi-point turn if needed, planned with the real footprint) to face the
        biggest patch of unseen floor near the target, so the camera actually looks into it."""
        g = self.robot.mapper.grid
        c, r = (int(round(v)) for v in g.cell(*target))
        k = int(radius_cm / g.res)
        r0, c0 = max(0, r - k), max(0, c - k)
        unk = (g.seen_from[r0:r + k, c0:c + k] == 0) & ~g.occupied_mask()[r0:r + k, c0:c + k]
        ys, xs = np.nonzero(unk)
        if len(xs) < 10:
            return
        px, py = tank_shape.pivot(self.robot.pose)
        ux, uy = g.world(c0 + xs.mean(), r0 + ys.mean())
        want = math.degrees(math.atan2(ux - px, uy - py)) % 360
        lp = LatticePlanner(g, pose=self.robot.pose)
        acts = lp.plan(self.robot.pose, (px, py), goal_r_cm=5.0, no_turns=self.no_turns, back_track=self.back_track[-600:],
                       goal_heading=int(round(want / 45.0)) % 8, max_expand=20000)
        if not acts:
            return
        self.log(f"  facing the unseen floor at {want:.0f} deg: {acts[:6]}")
        for kind, v in acts[:6]:
            if kind == "turn":
                _, reason = self.robot.turn(v)
                if reason in ("blocked", "climbing"):
                    return
            else:
                driven, reason = self.robot.straight(v, min_gap=2.0)
                if reason != "distance reached":
                    return

    def _lattice_frontier(self, near_cm=0.0, far_cm=10.0, skip_cm=4.0, see_cm=2.5, facing_steps=1):
        acts, target = self._lattice_frontier_once(near_cm, far_cm, skip_cm, see_cm, facing_steps)
        if acts is None:
            # Before 'nothing left': small frontier clusters too. At corridor ends a wall in the
            # camera's blind zone leaves only thin slivers of unknown next to seen floor, below the
            # usual 8-cell / 12 cm2 bar (sim_hard, 21 Dec: runs quit with 49 frontier cells unvisited).
            acts, target = self._lattice_frontier_once(near_cm, far_cm, skip_cm, see_cm, facing_steps,
                                                      min_cells=2, min_gain=4.0)
        return acts, target

    def _lattice_frontier_once(self, near_cm=0.0, far_cm=10.0, skip_cm=4.0, see_cm=2.5, facing_steps=1,
                               min_cells=8, min_gain=None):
        """Nearest viewpoint of an unexplored spot that the real footprint can reach: the pivot
        6-14 cm from the spot with the camera pointing at it (within 22 deg). The camera sees
        nothing closer than ~8 cm, and backing in (the planner prefers reversing in narrow
        corridors) left the camera facing away: the tank passed within 5 cm of Luigi unseen.
        Respects the fence, the outside zone, and spots already visited, failed or outside."""
        from planner import MIN_GAIN_CM2, expected_gain, frontier_targets, outside_zone
        g = self.robot.mapper.grid
        out_zone = outside_zone(g)
        cands = []
        for gx, gy, size in frontier_targets(g, min_cells):
            wx0, wy0 = g.world(gx, gy)
            if expected_gain(g, wx0, wy0, outside=out_zone) < (MIN_GAIN_CM2 if min_gain is None else min_gain):
                continue
            if self.y_min is not None and wy0 < self.y_min:
                continue
            if any(math.hypot(wx0 - bx, wy0 - by) <= skip_cm
                   for bx, by in self.blacklist + self.outside_targets + self.visited_targets):
                continue
            cands.append((wx0, wy0))
        if not cands:
            return None, None
        goal = np.zeros((8, g.n, g.n), bool)
        free = g.free_mask()
        r_far = int(far_cm / g.res) + 1
        for fx, fy in cands:
            fc, fr = (int(round(v)) for v in g.cell(fx, fy))
            r0, r1 = max(0, fr - r_far), min(g.n, fr + r_far + 1)
            c0, c1 = max(0, fc - r_far), min(g.n, fc + r_far + 1)
            rows, cols = np.mgrid[r0:r1, c0:c1]
            wx, wy = g.world(cols, rows)
            d = np.hypot(fx - wx, fy - wy)
            ring = (d >= near_cm) & (d <= far_cm) & free[r0:r1, c0:c1]
            k = np.round((np.degrees(np.arctan2(fx - wx, fy - wy)) % 360) / 45.0).astype(int) % 8
            for kk in range(8):
                for dk in range(-facing_steps, facing_steps + 1):      # camera roughly toward the spot
                    goal[kk, r0:r1, c0:c1] |= ring & (k == (kk + dk) % 8)
        lp = LatticePlanner(g, pose=self.robot.pose)
        px, py = tank_shape.pivot(self.robot.pose)
        rows_all, cols_all = np.mgrid[0:g.n, 0:g.n]
        wxa, wya = g.world(cols_all, rows_all)
        not_here = np.hypot(wxa - px, wya - py) > 1.5                    # else it 'arrives' without moving
        acts = None
        if ARRIVE_FACING:
            acts, reached = lp.plan_to_mask(self.robot.pose, goal & not_here[None], no_turns=self.no_turns, back_track=self.back_track[-600:])
        if acts is None:
            # fallback: get to the spot itself, any heading (then face_unknown turns toward it)
            near = np.zeros((g.n, g.n), bool)
            for fx, fy in cands:
                near |= np.hypot(wxa - fx, wya - fy) <= see_cm
            acts, reached = lp.plan_to_mask(self.robot.pose, near & not_here, no_turns=self.no_turns, back_track=self.back_track[-600:])
        if acts is None:
            # Last resort before giving up: reversing onto floor only assumed free (never seen - the
            # camera can't see within ~8 cm), but at most MAX_BLIND_REVERSE cm in the whole plan, done
            # slowly (_drive_lattice). The strict rule alone left the tank boxed in with most of the
            # maze unexplored (sim_hard, 21 Dec).
            # The blind stretch is allowed only straight back from where the tank stands now, inside the
            # search: filtering the cheapest unlimited plan afterwards threw away the short reverses
            # whenever a longer one reached a nearer spot (sim_hard seed 23, 21 Dec: quit after 43 s
            # with a 1.4 cm reverse-and-go available).
            acts, reached = lp.plan_to_mask(self.robot.pose, near & not_here, no_turns=self.no_turns,
                                            back_track=self.back_track[-600:] + self._blind_back_points())
            if acts is not None and any(k == "move" and v < 0 for k, v in acts):
                self.blind_reverses += 1
                self._gentle_reverse = True
        if acts is None:
            return None, None
        # report the spot being looked at (nearest candidate the viewpoint faces), for visited/failed lists
        rx, ry = reached
        target = min(cands, key=lambda c: abs(math.hypot(c[0] - rx, c[1] - ry) - 10.0))
        return acts, target

    def _blind_back_points(self):
        """Pivot points up to MAX_BLIND_REVERSE cm straight behind the tank, at its lattice heading:
        the only floor never seen that a plan may reverse onto (slowly - see _drive_lattice)."""
        px, py = tank_shape.pivot(self.robot.pose)
        k = int(round(self.robot.pose[2] / 45.0)) % 8
        h = k * 45.0
        fx, fy = math.sin(math.radians(h)), math.cos(math.radians(h))
        return [(px - fx * d, py - fy * d, h) for d in np.arange(0.0, MAX_BLIND_REVERSE + 0.01, 0.25)]

    def _hold_heading(self, tol_deg=HOLD_TOL_DEG):
        """Turn back to the nearest 45 deg lattice heading if more than tol_deg off."""
        h = self.robot.pose[2]
        err = angle_diff(round(h / 45.0) * 45.0, h)
        if tol_deg < abs(err) < 22.5:
            self.robot.turn(err)

    def _straight_held(self, dist, chunk_cm=HOLD_CHUNK_CM, **kw):
        """A planned straight move on the lattice heading: lined up first and again every chunk_cm.
        Turns end 1-10 deg past the target (live, measured 21 Dec) and the heading creeps on long
        drives; uncorrected, a 39 cm leg ended 3-5 cm to one side, pressed flat against a wall where
        no turn is possible (sim_hard seeds 19, 21: thousands of blocked turns)."""
        done, reason = 0.0, "distance reached"
        sign = 1 if dist > 0 else -1
        while abs(dist) - done > 0.05:
            self._hold_heading()
            step = min(chunk_cm, abs(dist) - done)
            driven, reason = self.robot.straight(sign * step, **kw)
            done += driven
            if reason != "distance reached":
                break
        return done, reason

    def _drive_lattice(self, target, budget_cm=10.0, max_actions=4, acts=None):
        """Plans with the real footprint and drives the first few actions. Returns (reached, reason):
        reason 'partial' = progress made, re-plan; anything else = this target failed for now."""
        if acts is None:
            self._gentle_reverse = False
            acts = LatticePlanner(self.robot.mapper.grid, pose=self.robot.pose).plan(self.robot.pose, target, no_turns=self.no_turns, back_track=self.back_track[-600:])
        if acts is None:
            self.log("  no path the tank fits through")
            return False, "no footprint path"
        self.log(f"  plan: {acts[:6]}")
        moved = 0.0
        for i, (kind, v) in enumerate(acts):
            if self._check_found():
                return False, "target seen"
            if kind == "turn":
                h0 = self.robot.pose[2]
                done, reason = self.robot.turn(v)
                if reason in ("blocked", "climbing") and abs(done) < 2.0:
                    # wedged (no turn at all): wiggle 0.5 cm along the heading - back along its own
                    # track if it can, else forward - and try the turn once more
                    d = -0.5 if self.clear_behind >= 0.5 else 0.5
                    driven, _ = self.robot.straight(d, min_gap=1.5)
                    if d < 0:
                        self.clear_behind -= driven
                    done, reason = self.robot.turn(v)
                if reason == "climbing" and self.climbs_in_row < 2:
                    # The nose rode up a wall at this exact angle. Usually temporary: turn back, shift
                    # 1 cm (back along its track if it can, else forward) and let the planner try again.
                    # Banning the turn and failing the target on every climb used up all targets in
                    # under a minute in tight spots (sim_hard seed 4, 21 Dec).
                    self.climbs_in_row += 1
                    self.robot.turn(-done if abs(done) > 1.0 else 0.0) if abs(done) > 1.0 else None
                    d = -1.0 if self.clear_behind >= 1.0 else 1.0
                    self.robot.straight(d, min_gap=2.0)
                    self.log(f"  turn climbed ({self.climbs_in_row} in a row): shifted {d:+.0f} cm, re-planning")
                    return False, "partial"
                if reason in ("blocked", "climbing"):
                    # a corner caught a wall (or kept climbing): never try this turn here again, and turn
                    # back to the last lattice heading (the way it came is clear)
                    self.climbs_in_row = 0
                    # the 45 deg step that was blocked, counted back from the turn's target heading. (It
                    # was rounded from the start heading, which was one step off whenever the turn held
                    # the small line-up correction or the tank sat a few degrees off the lattice: the
                    # planner never matched the ban and planned the same turn 2000+ times, sim_hard seed 21.)
                    sgn = 1 if v > 0 else -1
                    k_end = int(round((h0 + v) / 45.0))
                    left = max(1, math.ceil(abs(v - done) / 45.0 - 0.25))
                    k_from = (k_end - sgn * left) % 8
                    px, py = tank_shape.pivot(self.robot.pose)
                    self.no_turns.append((px, py, k_from, 1 if v > 0 else -1))
                    self._mark_sweep(px, py, k_from, 1 if v > 0 else -1)
                    back = angle_diff(k_from * 45.0, self.robot.pose[2])
                    if abs(back) > 1.0:
                        self.robot.turn(back)
                    self.log(f"  turn stopped: {reason}; won't turn that way here again")
                    return False, reason
                self.climbs_in_row = 0
                if abs(v) > 20:
                    self.clear_behind = 0.0
                continue
            if v > 0 and getattr(self.robot, "room_ahead", False):
                self.log("  the room is in view ahead: not driving out of the maze")
                return False, "maze edge"
            p0 = tank_shape.pivot(self.robot.pose)
            if v < 0 and self._gentle_reverse:
                # reversing onto never-seen floor: slowly and briefly, so a wall behind is only touched
                driven, reason = self._straight_held(v, min_gap=2.0, trust_map=True, speed=40, timeout=3.0)
            else:
                driven, reason = self._straight_held(v, min_gap=2.0, trust_map=True)
            if v > 0 and reason == "wall ahead" and driven < 0.5 and hasattr(self.robot, "wait"):
                # a sudden 'wall ahead' is often a false reading (shadow, floor-colour drift: live 21
                # Dec). A real wall stays put: look again, and retry once if the way is clear
                from drive import Driver
                self.robot.wait(0.3)
                if Driver.front_range(getattr(self.robot.mapper, "last_scan", []) or []) >= 3.0:
                    self.false_stops += 1
                    more, reason = self._straight_held(v - driven, min_gap=2.0, trust_map=True)
                    driven += more
            self.last_driven = driven
            if v > 0 and driven > 0.2:
                # remember the ground the body just covered (pivot line, this heading) as safe to back onto
                x1, y1, h1 = self.robot.pose
                p1 = tank_shape.pivot(self.robot.pose)
                n = max(1, int(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / 0.5))
                self.back_track += [(p0[0] + (p1[0] - p0[0]) * i / n, p0[1] + (p1[1] - p0[1]) * i / n, h1) for i in range(n + 1)]
            self.clear_behind = self.clear_behind + driven if v > 0 else max(0.0, self.clear_behind - driven)
            moved += driven
            if reason != "distance reached":
                self.log(f"  stopped: {reason}")
                if reason in ("wall ahead", "climbing") and driven < 1.0:
                    self._mark_edge(front=v > 0)        # the edge it pushed against touches a wall
                    self.contacts += 1
                return False, reason
            if moved >= budget_cm or i + 1 >= max_actions:
                return False, "partial"
        return True, "there"

    # --- main loop ---------------------------------------------------------------------------
    def run(self):
        if hasattr(self.robot, "calibrate_turn") and not getattr(self.robot, "calibrated", False):
            # live tank: correct the turn sensor first (it read turns ~30-40% too large on 20 Dec,
            # which rotated the map and drove the tank out of the maze). Spins once in place.
            self.status = "calibrating turns"
            try:
                self.robot.calibrate_turn()
            except Exception as e:                   # never lose the mission over the calibration
                self.log(f"turn calibration failed: {e}")
        self.status = "looking around"
        # start: a full survey turn to find the surrounding walls, openings and objects before planning.
        # (It was a small sweep after a live spin corrupted the pose; turns are now measured from
        # whole-image rotation, which keeps a spin accurate.)
        # full survey spin, even in a corridor: it finds the openings around the start. (On the live
        # tank this is safe only after calibrate_turn; uncalibrated, the spin rotated the map.)
        if not self.look_around(force=True):
            self.sweep()                  # no room to spin at the start: a small left-right look
        idle, last_t = 0, self.clock()
        while self.time_left() > 0:
            # safety: never loop without the robot moving (each leg should cost some time)
            idle = idle + 1 if self.clock() - last_t < 0.05 else 0
            last_t = self.clock()
            if idle >= 30:
                self.status = "stopped: no progress in 30 plans"
                break
            if self._check_found():
                self.status = "found"
                break
            grid = self.robot.mapper.grid
            if self.use_lattice:
                self._gentle_reverse = False
                acts, target = self._lattice_frontier()
                wps = None if acts is None else [target]
                self._acts = acts
            else:
                wps, target = plan_to_frontier(grid, self.robot.pose, self.blacklist + self.outside_targets + self.visited_targets,
                                               y_min=self.y_min, route=self.robot.mapper.route, prefer=self.current_target)
            self.current_target = target
            if wps is None and self.relooks < 5 and self.time_left() > 0.1 * self.budget and \
                    grid.free_mask().sum() * grid.res ** 2 < 150.0:
                # hardly any floor mapped yet (first turn climbed, close walls, few frames): that is
                # 'not looked enough', not 'nothing left' - watch a moment, then a small sweep
                self.relooks += 1
                self.log(f"almost nothing mapped yet ({grid.free_mask().sum() * grid.res ** 2:.0f} cm2): looking again")
                if hasattr(self.robot, "wait"):
                    self.robot.wait(1.0)
                self.sweep(half_deg=15)
                continue
            if wps is None and self.reactive < self.max_reactive and self.time_left() > 0.05 * self.budget:
                # The map has nothing reachable left, but battery remains: most likely the tank is
                # facing walls in its blind zone, so its map stopped growing (sim_hard 21 Dec: every
                # run quit with 70-90% of the maze unexplored). Move by what the camera sees now to
                # get a new viewpoint, then plan again.
                self.reactive += 1
                self.log(f"nothing reachable on the map: moving by the camera view (round {self.reactive})")
                self._reactive_step()
                continue
            has_notes = self.blacklist or self.no_turns or self.visited_targets or grid.contacts.any()
            if wps is None and has_notes and self.retries < self.max_retries and \
                    self.time_left() > 0.15 * self.budget:
                # Don't give up early. With battery left, 'nowhere to go' usually means the notes are
                # too pessimistic: turns remembered as blocked (often an unseen wall or a slightly-off
                # position, not a real dead end), approximate walls drawn by touch, failed and visited
                # spots. Simulation: all misses quit this way with ~75% of the battery unused.
                # Clear them all and look again; walls seen by the camera stay.
                self.retries += 1
                self.log(f"nowhere left to go with {self.time_left():.0f} s left: fresh slate, round {self.retries} "
                         f"(clearing {len(self.no_turns)} blocked turns, {int(grid.contacts.sum())} touch-wall cells, "
                         f"{len(self.blacklist) + len(self.visited_targets)} targets)")
                self.blacklist, self.failures, self.no_turns, self.visited_targets = [], [], [], []
                grid.contacts[:] = False
                self.current_target = None
                if not self.look_around():
                    self.sweep()
                continue
            if wps is None:
                self.status = "complete: no reachable frontier left"
                break
            self.legs += 1
            self.status = f"leg {self.legs}: to frontier ({target[0]:.0f}, {target[1]:.0f}) via {len(wps)} waypoints"
            self.log(self.status)
            reached = True
            reason = ""
            if self.use_lattice:
                reached, reason = self._drive_lattice(target, acts=self._acts)
                if reached:
                    self.reactive = 0     # real progress: a later stuck spot gets its own camera-guided moves
                    # there (within the planner's 3 cm): look from here (a full spin if there's room,
                    # else turn to face the unseen floor beyond the target), then never pick this
                    # spot again (an empty plan would 'reach' it again and again without moving)
                    self.current_target = None
                    # a full spin if there's room (dropping it found less in simulation, 21 Dec),
                    # else face the unseen floor and take a small look
                    if not self.look_around():
                        self.face_unknown(target)
                        self.sweep()
                    self.visited_targets.append(target)
            for wx, wy in ([] if self.use_lattice else wps[:3]):   # drive a few waypoints, then re-plan
                ok, reason = self.goto(wx, wy)
                if self._check_found():
                    break
                if not ok:
                    reached = False
                    self.log(f"  stopped: {reason}")
                    if reason in ("wall ahead", "climbing") and self.last_driven < 1.0:
                        # stopped at once: something it can't see blocks this way (usually a wall
                        # end it is cutting round). Remember it as a wall so the next plan goes wider.
                        self.robot.mapper.grid.mark_contact(*self.robot.pose)
                        self.contacts += 1
                    if reason == "wall ahead":
                        self.unstick()
                    break
            if self.found:
                self.status = "found"
                break
            x, y, _ = self.robot.pose
            if math.hypot(target[0] - x, target[1] - y) < 2.5 or (not reached and reason != "partial"):
                self.current_target = None
            if math.hypot(target[0] - x, target[1] - y) < 2.5:
                if not self.look_around():  # at the frontier: look from here (if there's room)
                    self.sweep()
            if not reached and reason == "partial":
                pass                            # made progress; keep the target and re-plan on the newer map
            elif not reached and reason == "maze edge":
                self.outside_targets.append(target)   # that frontier lies outside the maze: never again
                self.edges += 1
                self._turn(self.open_side() * 90)   # turn back toward the maze's open floor
            elif not reached:
                self.failures.append(target)
                tries = sum(1 for fx, fy in self.failures if math.hypot(fx - target[0], fy - target[1]) < 3.0)
                if tries >= 3:
                    self.blacklist.append(target)
        else:
            self.status = "stopped: battery budget used"
        self.log(f"exploration {self.status} after {self.clock() - self.t0:.0f} s, {self.legs} legs")
        return self.status
