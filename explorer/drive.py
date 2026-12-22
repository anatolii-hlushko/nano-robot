"""Closed-loop driving on top of the mapper: straight lines and turns measured by floor odometry
(with the map's wall-alignment heading correction), stopping before walls.

The tank's tracks are open loop and uneven (it veers) and its speed changes with the battery.
These controllers send track commands at ~10 Hz and correct them from what the camera measures.
When the camera can't see floor (nose close to a wall, mid-turn in a narrow corridor), a motor
model bridges the gap; its speed and turn rate are learned online whenever odometry works.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mcp"))
from nanotank_mcp import DriveSocket  # noqa: E402  (the MCP server's WebSocket client)
from room_view import room_in_view  # noqa: E402

PERIOD = 0.1   # control period, s (the firmware stops after 0.5 s of silence)


def angle_diff(a, b):
    return (a - b + 180) % 360 - 180


# OFF: on real photos (20 Dec) the floor scan ends ~14 cm into the open room and flagged the
# Luigi photo as 'outside', so this check is unreliable live until the floor model handles far floor.
EDGE_GUARD = False


def looking_out(scan, maze_size_cm, half_width_deg=8, share=0.7):
    """True when the view straight ahead runs out of the maze: most central rays see floor past
    the maze size (or to the horizon) with no wall. Inside the block maze a wall is always within
    maze_size_cm ahead, so this doesn't depend on knowing the heading or the map: it's what the
    camera sees right now. A range of 0 (wall too close to see) counts as a wall."""
    if not EDGE_GUARD:
        return False
    centre = [(r, hit) for b, r, hit in scan or [] if abs(b) <= half_width_deg]
    if not centre:
        return False
    open_rays = sum(1 for r, hit in centre if not hit or r > maze_size_cm)
    return open_rays >= share * len(centre)


class MotorModel:
    """Learned speed (cm/s) and spin rate (deg/s) at 100% power; scaled linearly with power."""

    def __init__(self, cm_s=4.0, deg_s=120.0):
        self.cm_s, self.deg_s = cm_s, deg_s

    def predict(self, left, right, dt):
        fwd = (left + right) / 200 * self.cm_s * dt
        turn = (left - right) / 200 * self.deg_s * dt
        return (0.0, fwd, turn)

    def learn(self, left, right, dt, motion, rate=0.2):
        if motion is None or dt <= 0:
            return
        _, dZ, dh = motion
        fwd_cmd, turn_cmd = (left + right) / 200, (left - right) / 200
        if abs(fwd_cmd) > 0.3 and abs(turn_cmd) < 0.15:
            est = dZ / (fwd_cmd * dt)
            if 0.5 < est < 15:
                self.cm_s += rate * (est - self.cm_s)
        if abs(turn_cmd) > 0.3 and abs(fwd_cmd) < 0.15:
            est = dh / (turn_cmd * dt)
            if 20 < est < 400:
                self.deg_s += rate * (est - self.deg_s)


class Driver:
    def __init__(self, camera, mapper, log=print):
        self.camera, self.mapper, self.log = camera, mapper, log
        self.room_ahead = False       # the camera sees the open room ahead (room_view)
        self.recorder = None          # recorder.Recorder: saves frames and state for replay
        self.last_frame = None
        self.ws = DriveSocket()
        self.motor = MotorModel()
        self.frame_idx = 0
        self.lost = 0                  # consecutive frames without an odometry fix
        self.cmd = (0.0, 0.0)          # last track command, percent
        self.t_last = time.time()
        self.last_scan = []
        self.history = []              # recent (floor fraction just ahead, range ahead), for climb detection
        self.detection = None          # set by the target watcher; stops the current move
        self.abort = False             # set to stop everything (mission stop)

    def climbing(self):
        """True when the floor just ahead vanished within ~3 frames although no wall was close:
        the tank's nose is riding up onto a block (or it was lifted). Walls approach gradually."""
        h = self.history[-4:]
        if len(h) < 4:
            return False
        (b0, r0), (b1, _r1) = h[0], h[-1]
        return b0 >= 0.4 and b1 <= 0.05 and r0 >= 9.0

    @property
    def pose(self):
        return self.mapper.pose

    def close(self):
        try:
            self.send(0, 0)
        finally:
            self.ws.close()

    def send(self, left_pct, right_pct):
        left_pct, right_pct = max(-100, min(100, left_pct)), max(-100, min(100, right_pct))
        self.ws.send(round(left_pct * 2.55), round(right_pct * 2.55))
        self.cmd = (left_pct, right_pct)

    def step(self):
        """Grabs the next frame and updates the map. Returns (frame, scan, odometry motion or None)."""
        for attempt in range(10):          # up to ~15 s: the stream reconnects by itself
            try:
                self.frame_idx, t, frame = self.camera.latest(self.frame_idx)
                break
            except TimeoutError:
                # the stream stalled (WiFi or a sagging battery): stop the motors and wait for it
                # rather than end the mission (21 Dec live: one stall ended a 3-minute run)
                self.send(0, 0)
                self.log("camera stream stalled; waiting")
                if attempt == 9:
                    raise
        dt, self.t_last = t - self.t_last, t
        hint = self.motor.predict(*self.cmd, dt)
        scan = self.mapper.process(frame, motion_hint=hint)
        measured = self.mapper.last_source in ("floor", "rotation")
        motion = self.mapper.last_motion if measured else None
        self.motor.learn(*self.cmd, dt, motion)       # learn only from measured motion, never from itself
        self.lost = 0 if measured else self.lost + 1
        self.last_scan = scan
        self.last_frame = frame
        # looking out of the maze at the open room? mark that direction outside the maze
        maze_size = getattr(self.mapper, "maze_size_cm", None)
        # Not while turning: motion blur smears floor and walls together and the floor seemed to run
        # on (21 Dec live: the opening spin marked nearly every direction outside). One sighting
        # adds 1 hit; a direction counts as outside after 3 (grid.outside_mask).
        spinning = getattr(self.mapper, "spinning", False)
        # ...and the main floor scan (the floor colour learned during the run) must agree the floor
        # runs on ahead: a pale block wall filling the view passed the room check in daylight
        # (21 Dec replay), but the floor scan sees that wall right in front
        self.room_ahead = bool(maze_size) and not spinning and \
            self.front_range(scan, ignore_blind=False) >= 15.0 and room_in_view(frame, maze_size, self.mapper.cam)
        if self.room_ahead:
            self.mapper.grid.mark_outside_view(self.pose, hits=1)
        if self.recorder is not None:
            m = self.mapper.last_motion
            try:
                self.recorder.frame(self.frame_idx, frame, {
                    "cam_t": round(t, 3), "cmd": [round(c, 1) for c in self.cmd],
                    "pose": [round(v, 2) for v in self.pose], "src": self.mapper.last_source,
                    "motion": [round(float(v), 3) for v in m] if m is not None else None,
                    "spin": bool(spinning), "room": bool(self.room_ahead),
                    "front": round(float(self.front_range(scan)), 1)})
            except Exception as e:                       # never let recording stop the tank
                self.log(f"recorder error: {e}")
                self.recorder = None
        self.history = (self.history + [(getattr(self.mapper, "last_bottom", 1.0), self.front_range(scan))])[-10:]
        return frame, scan, motion

    @staticmethod
    def front_range(scan, half_width_deg=6, blocked_share=0.6, near_cm=99.0, ignore_blind=False):
        """Distance to what is straight ahead (the central +-6 deg only). A ray with range 0 saw a
        wall closer than the camera can see. Returns the typical range of the central rays when
        most of them are blocked, else 99 (open). In 7 cm corridors a slightly-off heading puts a
        side wall into the edge of the view; that must not count as a wall ahead."""
        centre = [(r, hit) for b, r, hit in scan if abs(b) <= half_width_deg]
        if ignore_blind:
            # trust the map for walls closer than the camera sees (range 0): the planner already
            # checked the footprint against walls mapped from farther away
            centre = [(r, hit) for r, hit in centre if not (hit and r <= 0)]
        if not centre:
            return 99.0
        blocked = sorted(r for r, hit in centre if hit)
        if len(blocked) < blocked_share * len(centre):
            return 99.0
        return blocked[len(blocked) // 2]

    def stop(self, settle=0.3):
        end = time.time() + settle
        while time.time() < end:
            self.send(0, 0)
            try:
                self.step()
            except TimeoutError:
                pass
            time.sleep(PERIOD / 2)

    def wait(self, seconds=1.0):
        """Stand still and keep processing frames (the map firms up from repeated views)."""
        self.stop()
        end = time.time() + seconds
        while time.time() < end and not self.abort:
            self.step()

    def straight(self, dist_cm, speed=60, min_gap=6.0, timeout=12.0, kp=2.0, trim=0.0, trust_map=False):
        """Drives dist_cm forward (negative = backward) holding the start heading.

        Stops early when a wall is closer than min_gap ahead (a range of 0 means closer than the
        camera can see, which also stops it). trim (percent) is added to the left track and taken
        from the right one, to cancel the tank's veer. Returns (distance driven, reason).
        """
        self.step()
        x0, y0, h0 = self.pose
        sign = 1 if dist_cm >= 0 else -1
        t_end = time.time() + timeout
        reason = "timeout"
        out_frames = 0
        maze_size = getattr(self.mapper, "maze_size_cm", None)
        while time.time() < t_end:
            frame, scan, motion = self.step()
            if sign > 0 and maze_size:
                out_frames = out_frames + 1 if (self.room_ahead or looking_out(scan, maze_size)) else 0
                if out_frames >= 2:                  # two frames in a row: not a one-frame glitch
                    reason = "maze edge"
                    break
            x, y, h = self.pose
            if math.hypot(x - x0, y - y0) >= abs(dist_cm):
                reason = "distance reached"
                break
            if sign > 0 and self.front_range(scan, ignore_blind=trust_map) < min_gap:
                reason = "wall ahead"
                break
            if sign > 0 and self.climbing():
                reason = "climbing"
                break
            if self.detection is not None and sign > 0:
                reason = "target seen"
                break
            if self.abort:
                reason = "aborted"
                break
            if self.lost > 15 and sign > 0:
                # forward needs eyes; backing out (usually from a wall the camera is too close to see
                # past) runs on the motor model's distance estimate instead of giving up
                reason = "odometry lost"
                break
            err = angle_diff(h0, h)                    # positive: need to turn right
            # A tank turns by the left-minus-right speed difference the same way whether it drives
            # forward or back, so the correction must NOT flip sign when reversing. It used to
            # (* sign), which pushed the wrong way and spun the tank while backing up: 57 and 102 deg
            # in the 21 Dec recordings, first blamed on a track dragging along a wall.
            # gentler when reversing: the camera looks away from the motion, the heading reading is
            # noisier, and full gain over-steered (21 Dec: swung +-10 deg, ended 14-20 deg off)
            lim, gain = (25, kp) if sign > 0 else (15, kp * 0.5)
            corr = max(-lim, min(lim, gain * err))
            self.send(sign * speed + trim + corr, sign * speed - trim - corr)
            time.sleep(max(0.0, PERIOD - 0.03))
        self.stop()
        if reason == "climbing":            # back down the way it came, then report
            self.send(-60, -60)
            time.sleep(0.6)
            self.stop()
            self.history.clear()
        x, y, h = self.pose
        driven = math.hypot(x - x0, y - y0)
        self.log(f"straight: {driven:.1f} of {abs(dist_cm):.1f} cm ({reason}), heading drift {angle_diff(h, h0):+.1f} deg")
        return driven, reason

    def calibrate_turn(self, step_deg=20, min_total=240, max_total=560, min_score=0.8):
        # min_score: same-place matches scored >= 0.95 offline (blur, noise, lighting), different
        # maze views <= 0.74 (two wall-filled corners), so 0.8 separates them
        """Corrects the turn sensor: spins clockwise in steps until the start view comes back,
        which is exactly 360 deg. scale *= 360 / (sensor's total). Then puts the heading back to the
        start heading and clears the map drawn during the spin (it was drawn with the wrong angles).
        Returns the new scale, or None if the start view was never recognised (scale unchanged)."""
        from odometry import view_offset
        rot = self.mapper.rot
        frame, _, _ = self.step()
        ref = frame.copy()
        x0, y0, h0 = self.pose
        total, cands = 0.0, []
        while total < max_total and not self.abort:
            try:
                turned, _ = self.turn(step_deg)
                total += turned
                if total < min_total:
                    continue
                frame, _, _ = self.step()
            except TimeoutError:                     # camera stream stalled: give up calibrating, don't crash
                self.stop()
                self.log(f"turn calibration: camera stalled after {total:.0f} deg; scale stays {rot.scale:.2f}")
                return None
            off, score = view_offset(ref, frame, self.mapper.cam)
            self.log(f"  calibration: sensor total {total:.0f} deg, start-view match {score:.2f} at {off:+.1f} deg")
            cands.append((score, total, off))
            # past the best match: the score has dropped clearly below the best one seen
            if len(cands) >= 3 and max(c[0] for c in cands) >= min_score and score < max(c[0] for c in cands) - 0.15:
                break
        good = [c for c in cands if c[0] >= min_score]
        if not good:
            self.log(f"turn calibration: start view not found after {total:.0f} deg (sensor); scale stays {rot.scale:.2f}")
            return None
        score, at_total, off = max(good)
        true_at = 360.0 - off                       # the true turn when that frame was taken
        new_scale = max(0.5, min(1.6, rot.scale * true_at / at_total))
        # the true heading now: the turns after the matched frame, converted to the new scale
        true_now = (true_at + (total - at_total) * new_scale / rot.scale) % 360
        rot.scale = new_scale
        self.mapper.reset_map(pose=(x0, y0, (h0 + true_now) % 360))
        self.log(f"turn calibration: start view back at {at_total:.0f} deg (sensor) = {true_at:.0f} deg true "
                 f"(match {score:.2f}); turn scale now {new_scale:.2f}")
        return new_scale

    def turn(self, angle_deg, speed=45, timeout=8.0, tol=3.0):
        """Spins in place by angle_deg (clockwise positive). Odometry measures it while the floor is
        visible; the learned motor model fills the gaps when the camera faces a wall."""
        self.step()
        self.mapper.spinning = True
        h0 = self.pose[2]
        target = (h0 + angle_deg) % 360
        t_end = time.time() + timeout
        reason = "timeout"
        tilt = 0.0
        while time.time() < t_end:
            self.step()
            tilt += getattr(self.mapper.rot, "pitch", 0.0)
            if tilt > 5.0:
                # nose riding up a wall: stop, rock back the other way a moment, report it
                reason = "climbing"
                self.send(-45 if angle_deg > 0 else 45, 45 if angle_deg > 0 else -45)
                time.sleep(0.25)
                break
            err = angle_diff(target, self.pose[2])
            if abs(err) <= tol:
                reason = "angle reached"
                break
            if self.abort:
                reason = "aborted"
                break
            s = speed if abs(err) > 20 else max(35, speed * abs(err) / 20)   # slow down near the target
            s = s if err > 0 else -s
            self.send(s, -s)
            time.sleep(max(0.0, PERIOD - 0.03))
        self.stop()
        self.mapper.spinning = False
        turned = angle_diff(self.pose[2], h0)
        self.log(f"turn: {turned:+.1f} of {angle_deg:+.1f} deg ({reason}); motor model "
                 f"{self.motor.cm_s:.1f} cm/s, {self.motor.deg_s:.0f} deg/s")
        return turned, reason
