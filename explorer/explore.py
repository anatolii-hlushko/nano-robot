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

import numpy as np

from drive import angle_diff, looking_out
from planner import plan_to_frontier


class Explorer:
    def __init__(self, robot, time_budget_s=780.0, look_step_deg=45, log=print, clock=time.time, y_min=None):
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
        self.max_retries = 3
        self.legs = 0
        self.last_driven = 0.0
        self.contacts = 0             # walls found by touch
        self.edges = 0                # times it refused to drive out of the maze
        self.outside_targets = []     # frontiers found to lie out of the maze (kept through retries)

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
        if not force and (self.in_corridor() or self.clearance() < min_clearance):
            return False
        steps = steps or int(360 / self.look_step)
        for _ in range(steps):
            if self._check_found() or self.time_left() <= 0:
                break
            self.robot.turn(self.look_step)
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
        self._turn(self.open_side() * turn_deg)

    def sweep(self, half_deg=30):
        """Small left-right look: widens the view without a full spin."""
        for a in (-half_deg, 2 * half_deg, -half_deg):
            if self._check_found():
                return
            self.robot.turn(a)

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

    # --- main loop ---------------------------------------------------------------------------
    def run(self):
        if hasattr(self.robot, "calibrate_turn"):
            # live tank: correct the turn sensor first (it read turns ~30-40% too large on 20 Dec,
            # which rotated the map and drove the tank out of the maze). Spins once in place.
            self.status = "calibrating turns"
            self.robot.calibrate_turn()
        self.status = "looking around"
        # start: a full survey turn to find the surrounding walls, openings and objects before planning.
        # (It was a small sweep after a live spin corrupted the pose; turns are now measured from
        # whole-image rotation, which keeps a spin accurate.)
        # full survey spin, even in a corridor: it finds the openings around the start. (On the live
        # tank this is safe only after calibrate_turn; uncalibrated, the spin rotated the map.)
        self.look_around(force=True)
        while self.time_left() > 0:
            if self._check_found():
                self.status = "found"
                break
            grid = self.robot.mapper.grid
            wps, target = plan_to_frontier(grid, self.robot.pose, self.blacklist + self.outside_targets, y_min=self.y_min,
                                           route=self.robot.mapper.route, prefer=self.current_target)
            self.current_target = target
            if wps is None and self.blacklist and self.retries < self.max_retries and \
                    self.time_left() > 0.2 * self.budget:
                # don't give up early: the map has improved since those targets failed, so try them again
                self.retries += 1
                self.log(f"retrying {len(self.blacklist)} blacklisted frontier(s), round {self.retries}")
                self.blacklist, self.failures = [], []
                continue
            if wps is None:
                self.status = "complete: no reachable frontier left"
                break
            self.legs += 1
            self.status = f"leg {self.legs}: to frontier ({target[0]:.0f}, {target[1]:.0f}) via {len(wps)} waypoints"
            self.log(self.status)
            reached = True
            reason = ""
            for wx, wy in wps[:3]:          # drive a few waypoints, then re-plan on the newer map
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
            if math.hypot(target[0] - x, target[1] - y) < 2.5 or not reached:
                self.current_target = None
            if math.hypot(target[0] - x, target[1] - y) < 2.5:
                if not self.look_around():  # at the frontier: look from here (if there's room)
                    self.sweep()
            if not reached and reason == "maze edge":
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
