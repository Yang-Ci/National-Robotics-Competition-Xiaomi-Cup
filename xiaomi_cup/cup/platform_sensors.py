"""LCM body motion and RGB-D adapter. No ROS dependencies or motor output."""

from collections import deque
from dataclasses import replace
from math import cos, sin

import numpy as np

from .inertial import Travel, attitude
from .onboard import Reading


class BodyStream:
    """Integrate firmware-estimated body velocity and gyro, never global XYZ/yaw.

    Methods are called under the transport's lock. The short buffer lets an
    incoming image use the inertial sample closest to its exposure.
    """

    def __init__(self):
        self.samples = deque(maxlen=128)
        self.velocity = None

    def add(self, stamp, roll, pitch, rate, v_body):
        if (
            not np.isfinite([stamp, roll, pitch, *rate, *v_body]).all()
            or abs(roll) > 0.7
            or abs(pitch) > 0.7
        ):
            self.samples.clear()
            self.velocity = None
            return
        prev = self.samples[-1] if self.samples else None
        dt = stamp - prev.stamp if prev else 0.0
        if prev and dt <= 0.0:
            return
        if dt > 0.12:
            self.samples.clear()
            self.velocity = None
            prev = None
        x, y, a = (prev.x, prev.y, prev.yaw) if prev else (0.0, 0.0, 0.0)
        dz = (sin(roll) * rate[1] + cos(roll) * rate[2]) / cos(pitch)
        if prev:
            a += 0.5 * dt * (dz + self.velocity[2])
        vx, vy, _ = attitude(roll, pitch, a) @ v_body
        if prev:
            x += 0.5 * dt * (vx + self.velocity[0])
            y += 0.5 * dt * (vy + self.velocity[1])
        self.velocity = vx, vy, dz
        # Height is filled from the exposure's depth plane. Contact count is
        # unknown on this LCM channel, so use conservative odometry covariance.
        self.samples.append(Travel(stamp, x, y, a, roll, pitch, 0.0, 0))

    def pair(self, image_stamp):
        if not self.samples:
            return None, None
        current = self.samples[-1]
        nearest = (
            min(self.samples, key=lambda s: abs(s.stamp - image_stamp))
            if image_stamp is not None
            else None
        )
        if nearest is not None and abs(nearest.stamp - image_stamp) > 0.04:
            nearest = None
        return current, nearest


def floor_height(depth, optics, exposure):
    """Estimate body height on a level floor with aligned optical depth (m)."""
    w, h = optics.size
    if depth is None or depth.shape != (h, w):
        return None
    v, u = np.mgrid[int(0.64 * h) : h : 8, int(0.2 * w) : int(0.8 * w) : 8]
    z = depth[v, u]
    fx, fy, cx, cy = optics.intrinsics
    pts = np.stack(((u - cx) * z / fx, (v - cy) * z / fy, z), axis=-1)
    vertical = attitude(exposure.roll, exposure.pitch)[2]
    heights = -((pts @ optics.rotation + optics.position) @ vertical)
    valid = heights[(heights > 0.13) & (heights < 0.35) & np.isfinite(z) & (z > 0.08)]
    if len(valid) < max(16, 0.35 * z.size):
        return None
    centre = float(np.median(valid))
    return centre if np.median(np.abs(valid - centre)) < 0.022 else None


class LaneSource:
    def __init__(self, optics):
        self.optics = optics
        self.height = 0.22
        self.stamp = -1.0

    def sample(self, body, pair):
        stamp, bgr, depth = pair
        current, exposure = body(stamp)
        if current is None:
            return None
        if exposure is not None and stamp > self.stamp and depth is not None:
            h = floor_height(depth, self.optics, exposure)
            if h is not None:
                self.height = h
                self.stamp = stamp
                return Reading(
                    replace(current, height=h), bgr, depth, replace(exposure, stamp=stamp, height=h)
                )
            # Keep the watchdog live on missing/obstructed depth.
            self.stamp = stamp
            return Reading(
                replace(current, height=self.height),
                bgr,
                None,
                replace(exposure, stamp=stamp, height=self.height),
            )
        return Reading(replace(current, height=self.height))
