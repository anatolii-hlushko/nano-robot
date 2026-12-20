"""Closed-loop driving: straight lines and turns measured by floor odometry, with a wall stop.

The tank's tracks are open loop and uneven (it veers), and its speed changes with the battery.
These controllers send track commands at ~10 Hz and correct them from what the camera measures.
"""
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "mcp"))
from nanotank_mcp import DriveSocket  # noqa: E402  (the MCP server's WebSocket client)

from floor import range_scan  # noqa: E402

PERIOD = 0.1   # control period, s (the firmware stops after 0.5 s of silence)


def angle_diff(a, b):
    return (a - b + 180) % 360 - 180


class Driver:
    def __init__(self, camera, odom, floor_model, log=print):
        self.camera, self.odom, self.floor, self.log = camera, odom, floor_model, log
        self.ws = DriveSocket()
        self.frame_idx = 0
        self.lost = 0          # consecutive frames without an odometry fix

    def close(self):
        try:
            self.send(0, 0)
        finally:
            self.ws.close()

    def send(self, left_pct, right_pct):
        left = round(max(-100, min(100, left_pct)) * 2.55)
        right = round(max(-100, min(100, right_pct)) * 2.55)
        self.ws.send(left, right)

    def step(self):
        """Grabs the next frame, updates odometry. Returns (frame, floor mask, motion or None)."""
        self.frame_idx, _, frame = self.camera.latest(self.frame_idx)
        mask = self.floor.mask(frame, self.odom.cam_full.horizon)
        motion = self.odom.update(frame, mask)
        self.lost = 0 if motion else self.lost + 1
        return frame, mask, motion

    def front_range(self, mask, half_width_deg=12):
        scan = range_scan(mask, self.odom.cam_full)
        ahead = [r for b, r, hit in scan if hit and abs(b) <= half_width_deg]
        return min(ahead) if ahead else 99.0

    def stop(self, settle=0.3):
        end = time.time() + settle
        while time.time() < end:
            self.send(0, 0)
            try:
                self.step()
            except TimeoutError:
                pass
            time.sleep(PERIOD / 2)

    def straight(self, dist_cm, speed=60, min_gap=6.0, timeout=12.0, kp=2.0, trim=0.0):
        """Drives dist_cm forward (negative = backward) holding the start heading.

        Stops early when a wall is closer than min_gap ahead. trim (percent) is added to the left
        track and taken from the right one, to cancel the tank's veer. Returns the distance driven.
        """
        self.step()
        x0, y0, h0 = self.odom.pose
        sign = 1 if dist_cm >= 0 else -1
        t_end = time.time() + timeout
        driven, reason = 0.0, "timeout"
        while time.time() < t_end:
            frame, mask, motion = self.step()
            x, y, h = self.odom.pose
            driven = math.hypot(x - x0, y - y0)
            if driven >= abs(dist_cm):
                reason = "distance reached"
                break
            if sign > 0 and self.front_range(mask) < min_gap:
                reason = "wall ahead"
                break
            if self.lost > 8:
                reason = "odometry lost"
                break
            err = angle_diff(h0, h)                    # positive: need to turn right
            corr = max(-25, min(25, kp * err)) * sign
            self.send(sign * speed + trim + corr, sign * speed - trim - corr)
            time.sleep(max(0.0, PERIOD - 0.03))
        self.stop()
        x, y, h = self.odom.pose
        driven = math.hypot(x - x0, y - y0)
        self.log(f"straight: {driven:.1f} of {abs(dist_cm):.1f} cm ({reason}), heading drift {angle_diff(h, h0):+.1f} deg")
        return driven, reason

    def turn(self, angle_deg, speed=55, timeout=8.0, tol=3.0):
        """Spins in place by angle_deg (clockwise positive), measured by odometry."""
        self.step()
        h0 = self.odom.pose[2]
        target = (h0 + angle_deg) % 360
        t_end = time.time() + timeout
        reason = "timeout"
        while time.time() < t_end:
            frame, mask, motion = self.step()
            err = angle_diff(target, self.odom.pose[2])
            if abs(err) <= tol:
                reason = "angle reached"
                break
            if self.lost > 8:
                reason = "odometry lost"
                break
            s = speed if abs(err) > 20 else max(35, speed * abs(err) / 20)   # slow down near the target
            s = s if err > 0 else -s
            self.send(s, -s)
            time.sleep(max(0.0, PERIOD - 0.03))
        self.stop()
        turned = angle_diff(self.odom.pose[2], h0)
        self.log(f"turn: {turned:+.1f} of {angle_deg:+.1f} deg ({reason})")
        return turned, reason
