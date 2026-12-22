"""Wall-following search: the right-hand rule, using only what the camera sees right now.

In a maze without loops (a 'perfect' maze), keeping one hand on the wall walks every corridor and
comes back to the start - no map, no long-range planning. The map-based explorer kept giving up
in the hardest simulated mazes: facing walls closer than the camera can see, its map stopped
growing and it concluded nothing was left (sim_hard, 21 Dec). This needs only local answers: is
there floor ahead, to the right, to the left?

Each step:
  1. turn right 90 and look: open -> drive a step that way
  2. else face the original way: open -> drive a step forward
  3. else turn left: open -> drive a step
  4. else (dead end) turn round and drive back a step
'Open' = the floor straight ahead runs on at least open_cm (a wall closer than the camera can see
counts as closed), and the room is not in view (never leave the maze).

The target watcher keeps running in every frame as before (robot.detection / Explorer.found).
"""
import math

from explore import Explorer


class WallFollower(Explorer):
    def __init__(self, robot, time_budget_s=780.0, hand="right", step_cm=7.0, open_cm=18.0, **kw):
        # open_cm: floor must run on at least this far to count as an opening - past a corridor
        # width (12 cm read walls 13-16 cm away as openings in 15 cm corridors and the tank circled)
        super().__init__(robot, time_budget_s, **kw)
        self.hand = 1 if hand == "right" else -1
        self.step_cm, self.open_cm = step_cm, open_cm
        self.steps = 0

    # --- what the camera sees now -------------------------------------------------------------
    def _settle(self):
        if hasattr(self.robot, "wait"):
            self.robot.wait(0.3)          # a fresh, still frame after a turn

    def is_open(self, frames=3, need_cm=None):
        """Majority over a few frames: single frames often misread the floor just ahead as a wall
        (live 21 Dec; the live-like sim does the same on ~15% of frames)."""
        votes = []
        for i in range(frames):
            if i and hasattr(self.robot, "wait"):
                self.robot.wait(0.1)
            votes.append(self._open_now(need_cm=need_cm))
        return sum(votes) * 2 > len(votes)

    def _open_now(self, half_deg=8, share=0.6, need_cm=None):
        need = self.open_cm if need_cm is None else need_cm
        if getattr(self.robot, "room_ahead", False):
            return False                  # the room is in view: never drive out of the maze
        scan = getattr(self.robot.mapper, "last_scan", []) or []
        centre = [(r, hit) for b, r, hit in scan if abs(b) <= half_deg]
        if not centre:
            return False
        far = sum(1 for r, hit in centre if (not hit) or r >= need)
        return far >= share * len(centre)

    def _turn_look(self, deg, need_cm=None):
        """Turn to the maze axis deg away from the current one and report whether it's open that
        way. Absolute: the target is the nearest multiple of 90 deg in the map (kept aligned with the
        maze walls), so the ~5 deg overshoot of each turn doesn't build up and steer the tank into
        a wall. A blocked or climbing turn backs off 1 cm and retries once; still stuck = closed."""
        from drive import angle_diff
        h = self.robot.pose[2]
        axis = round(h / 90.0) * 90.0
        target = (axis + deg) % 360
        turn = angle_diff(target, h)
        if abs(turn) > 2.0:
            _, reason = self.robot.turn(turn)
            if reason in ("blocked", "climbing"):
                self.robot.straight(-1.0, min_gap=3.0)
                _, reason = self.robot.turn(angle_diff(target, self.robot.pose[2]))
                if reason in ("blocked", "climbing"):
                    return False, False
        self._settle()
        return True, self.is_open(need_cm=need_cm)

    def _step(self):
        driven, reason = self.robot.straight(self.step_cm, min_gap=3.0)
        if reason == "wall ahead" and driven < self.step_cm - 0.5 and self.is_open():
            # stopped early but the way is still clear: a false reading - drive the rest
            more, reason = self.robot.straight(self.step_cm - driven, min_gap=3.0)
            driven += more
        self.steps += 1
        return driven

    # --- main loop ----------------------------------------------------------------------------
    def run(self):
        self.status = "wall-following"
        self._settle()
        while self.time_left() > 0:
            if self._check_found():
                self.status = "found"
                break
            h = self.hand
            from drive import angle_diff
            fwd = round(self.robot.pose[2] / 90.0) * 90.0               # the direction of travel
            moved = False
            for rel in (90 * h, 0, -90 * h, 180):                      # wall side, on, other side, back
                target = (fwd + rel) % 360
                cur_axis = round(self.robot.pose[2] / 90.0) * 90.0
                # a side opening needs floor past the corridor width; going on or back needs only
                # room for a step
                need = self.open_cm if rel in (90, -90) else self.step_cm + 3.0
                ok, open_ = self._turn_look(angle_diff(target, cur_axis), need_cm=need)
                if ok and open_:
                    self._step()
                    moved = True
                    break
            if moved:
                continue
            # boxed in (turns climbing, nothing open): back off a little along the way it came
            self.robot.straight(-1.0, min_gap=3.0)
        else:
            self.status = "stopped: battery budget used"
        if self.found:
            self.status = "found"
        self.log(f"wall-following {self.status} after {self.clock() - self.t0:.0f} s, {self.steps} steps")
        return self.status
