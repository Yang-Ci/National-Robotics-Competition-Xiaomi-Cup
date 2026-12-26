"""Portable, sensor-only S-lane pilot. Starts from scratch for every traversal."""

from dataclasses import dataclass
from math import isfinite
from typing import Optional

import cv2
import numpy as np

from .ground_vision import Image, clearance
from .inertial import Travel
from .local_filter import LocalFilter
from .model import Command
from .opening import Opening
from .preview_control import MPC, Limits
from .ribbon import Ribbon, parameterize


@dataclass(frozen=True)
class Reading:
    """A fresh odometry estimate and optionally a synchronized RGB-D exposure."""

    travel: Travel
    bgr: Optional[np.ndarray] = None
    depth: Optional[np.ndarray] = None
    exposure: Optional[Travel] = None


class Navigator:
    """No course file, stage name, target pose, direction flag or simulator handle."""

    def __init__(self, optics, limits=None):
        self.optics = optics
        self.loc = LocalFilter()
        self.path = Ribbon()
        self.exit = Opening()
        self.mpc = MPC(limits or Limits())
        self.start = self.exposure = self.lost = None
        self.image = None
        self.frame_pose = np.zeros(3)
        self.clearance = None
        self.error = ""
        self.reason = ""
        self.done = False
        self.offset = 0.0
        self.sightings = [0, 0, 0]
        self.valid = False

    def command(self, v=0.0, w=0.0):
        # Move the torso through the gait. The RGB lens is rigidly mounted.
        return Command("curve", v, w, height=0.216, pitch=0.215, lift=0.024)

    def stop(self, reason, now, immediate=False):
        self.mpc.stop()
        self.reason = reason
        if self.lost is None:
            self.lost = now
        if immediate or now - self.lost > 1.20:
            self.error = reason
        return self.command()

    def step(self, now, dt, reading):
        if self.done or self.error:
            return self.command()
        if self.start is None:
            self.start = now
        if not reading or not 0.0 < dt <= 0.25:
            return self.stop("巡线传感器缺失", now, True)
        t = reading.travel
        if not (
            0.0 <= now - t.stamp <= 0.12
            and all(map(isfinite, (t.x, t.y, t.yaw, t.pitch, t.roll, t.height)))
            and 0.11 < t.height < 0.36
            and abs(t.roll) < 0.52
            and abs(t.pitch) < 0.58
        ):
            return self.stop("巡线姿态或测量时间无效", now, True)
        try:
            if self.loc.last is None or t.stamp != self.loc.last.stamp:
                self.loc.predict(t)
            if reading.bgr is not None:
                frame = reading.exposure or t
                if not 0 <= now - frame.stamp < 0.2 or not abs(t.stamp - frame.stamp) < 0.2:
                    return self.stop("相机和惯性数据不同步", now)
                if self.exposure is None or self.exposure < frame.stamp:
                    self.observe(t, reading)
        except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
            return self.stop(str(exc), now, True)
        if self.exposure is None or now - self.exposure > 0.24:
            return self.stop("前摄图像超时", now)
        if not self.valid:
            return self.stop("前摄图像无效", now)
        if self.clearance is None:
            return self.stop("前向深度无效", now)
        speed = self.mpc.v
        if self.clearance < 0.38 + 0.35 * speed + speed**2 / (2 * self.mpc.limits.acceleration):
            return self.stop("前方净空不足", now, True)
        if now - self.start < 0.68:
            return self.command()
        last = self.path.last_seen
        age = now - last if last is not None else float("inf")
        remaining = self.exit.remaining(self.loc)
        if self.exit.gate is not None:
            if self.loc.distance - self.exit.started > 1.75 or now - self.exit.last > 8.5:
                return self.stop("出口观测已过期", now, True)
        else:
            gap = 0.0 if last is None else self.loc.distance - self.path.last_distance
            # A corner alone may be an elbow. Approach it slowly with the
            # previous observed spline until an independent feature confirms it.
            timeout, max_gap = (2.4, 0.32) if self.exit.candidate else (0.65, 0.15)
            if age > timeout or gap > max_gap:
                return self.stop("丢失可用黄线", now)
        ref = self.path.sample(self.loc)
        if ref is None:
            return self.stop("缺少有效局部轨迹", now)
        s, direction = parameterize(ref)
        i = int(np.argmin(abs(s)))
        self.offset = float(ref[i, 1] * direction[i, 0] - ref[i, 0] * direction[i, 1])
        if abs(self.offset) > 0.22 or direction[i, 0] < 0.5 or not np.isfinite(ref).all():
            return self.stop("偏离观测走廊", now, True)
        self.lost = None
        self.reason = ""
        if remaining is not None and remaining < 0.009:
            self.done = True
            self.mpc.stop()
            return self.command()
        scale = 0.48 if age > 0.24 and self.exit.gate is None else 1.0
        v, w = self.mpc.step(ref, dt, scale, remaining)
        return self.command(v, w)

    def observe(self, t, reading):
        exposure = reading.exposure or t
        self.exposure = exposure.stamp
        bgr = reading.bgr
        self.image = Image(bgr, self.optics, t, reading.exposure)
        self.clearance = clearance(reading.depth, self.optics, exposure)
        self.valid = bool(np.ptp(bgr[::12, ::12, 1]) > 30)
        if not self.valid:
            self.path.accepted = np.empty(0, int)
            self.path.paired = False
        elif t.stamp - self.start >= 0.55:
            self.loc.correct(self.image.edges)
            self.path.update(self.loc, self.image, exposure.stamp, self.exit)
        self.frame_pose = self.loc.state.copy()
        index = 0 if not len(self.path.accepted) else (2 if self.path.paired else 1)
        self.sightings[index] += 1
