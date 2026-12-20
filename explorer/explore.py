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

from drive import angle_diff
from planner import plan_to_frontier


class Explorer:
    def __init__(self, robot, time_budget_s=780.0, look_step_deg=45, log=print, clock=time.time):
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
        self.retries = 0
        self.max_retries = 3
        self.legs = 0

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

    def look_around(self, steps=None, min_clearance=5.0):
        """Full turn in steps, but only where there's room. The camera sees nothing closer than
        ~7.5 cm, so spinning in a narrow corridor sees no walls and only adds heading drift."""
        if self.in_corridor() or self.clearance() < min_clearance:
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
            self.robot.turn(turn)
        driven, reason = self.robot.straight(dist, min_gap=min_gap)
        return reason == "distance reached", reason

    # --- main loop ---------------------------------------------------------------------------
    def run(self):
        self.status = "looking around"
        if not self.look_around():
            self.sweep()
        while self.time_left() > 0:
            if self._check_found():
                self.status = "found"
                break
            grid = self.robot.mapper.grid
            wps, target = plan_to_frontier(grid, self.robot.pose, self.blacklist)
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
            for wx, wy in wps[:3]:          # drive a few waypoints, then re-plan on the newer map
                ok, reason = self.goto(wx, wy)
                if self._check_found():
                    break
                if not ok:
                    reached = False
                    self.log(f"  stopped: {reason}")
                    if reason == "wall ahead":
                        self.robot.straight(-2.0)      # back off so the next turn has room
                    break
            if self.found:
                self.status = "found"
                break
            x, y, _ = self.robot.pose
            if math.hypot(target[0] - x, target[1] - y) < 2.5:
                if not self.look_around():  # at the frontier: look from here (if there's room)
                    self.sweep()
            if not reached:
                self.failures.append(target)
                tries = sum(1 for fx, fy in self.failures if math.hypot(fx - target[0], fy - target[1]) < 3.0)
                if tries >= 3:
                    self.blacklist.append(target)
        else:
            self.status = "stopped: battery budget used"
        self.log(f"exploration {self.status} after {self.clock() - self.t0:.0f} s, {self.legs} legs")
        return self.status
