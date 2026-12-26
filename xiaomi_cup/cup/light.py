"""Five-second stop referenced to the front feet, not to the camera."""

from collections import deque
from math import isfinite
from statistics import median


class LampStop:
    def __init__(self, config):
        self.front = config.front_offset
        self.target = config.motion.stop_gap
        self.measurements = deque(maxlen=3)
        self.hold_since = None
        self.count = None
        self.last_number = None
        self.station = None

    @property
    def complete(self):
        return self.count == 0

    def missing(self):
        self.hold_since = None
        self.measurements.clear()

    def step(self, now, s, fresh, along, remaining):
        """Return (allowed distance, speech, missing-input reason)."""
        if self.count is not None:
            if abs(along - self.station) > 0.05 or abs(s.speed) > 0.06:
                raise ValueError("倒计时期间机身移动")
            if now - self.last_number >= 1.0 and not s.speaking:
                self.count -= 1
                self.last_number = now
                if self.count:
                    return 0.0, str(self.count), ""
            return 0.0, "", ""

        v = s.vision
        if remaining <= 0.02:
            raise ValueError("黄灯区结束仍未停车")
        if not fresh or not v.depth_ok:
            self.missing()
            return 0.0, "", "无有效深度"
        if v.light_range is None:
            if self.station is not None:
                self.missing()
                return 0.0, "", "黄灯丢失"
            return remaining, "", ""

        gap = v.light_range - self.front
        if not isfinite(gap) or gap < 0.30:
            raise ValueError("黄灯距离异常")
        # Track a stationary lamp in the coordinate frame of this leg. Median
        # filtering in that frame avoids adding a fixed stopping delay at speed.
        location = along + gap
        if self.station is not None and abs(location - self.station) > 0.24:
            self.missing()
            return 0.0, "", "黄灯测距跳变"
        if not self.measurements or v.stamp > self.measurements[-1][0]:
            self.measurements.append((v.stamp, location))
            self.station = median(dist for _, dist in self.measurements)
        gap = min(gap, self.station - along)
        if gap > self.target + 0.04:
            self.hold_since = None
            return min(remaining, gap - self.target), "", ""
        if (
            abs(s.speed) > 0.025
            or len(self.measurements) < 3
            or self.station - along > self.target + 0.04
        ):
            self.hold_since = None
        elif self.hold_since is None:
            self.hold_since = now
        elif now - self.hold_since >= 0.30:
            self.count, self.last_number, self.station = 5, now, along
            return 0.0, "5", ""
        return 0.0, "", ""
