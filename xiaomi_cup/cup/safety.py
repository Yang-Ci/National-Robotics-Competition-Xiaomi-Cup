"""Fail closed on discontinuities, stale feedback and motion without progress."""

from math import hypot, isfinite

from .motion import wrap


class Watch:
    def __init__(self):
        self.previous = None
        self.anchor = None
        self.unacknowledged = None

    def check(self, now, s, command):
        if s.fault:
            return s.fault
        if not (
            s.pose.valid()
            and isfinite(s.speed)
            and 0 <= now - s.pose_time <= 0.30
            and 0 <= now - s.status_time <= 0.30
        ):
            return "定位或运动反馈无效"
        if self.previous is not None:
            old = self.previous
            dt = s.pose_time - old.pose_time
            if dt < 0 or s.status_time < old.status_time:
                return "传感器时间倒退"
            delta = hypot(s.pose.x - old.pose.x, s.pose.y - old.pose.y)
            turn = abs(wrap(s.pose.yaw - old.pose.yaw))
            if delta > 0.10 + 1.2 * dt or turn > 0.22 + 2.6 * dt:
                return "定位发生跳变"
        self.previous = s
        translating = hypot(command.forward, command.lateral) > 0.04
        rotating = abs(command.yaw) > 0.1
        if not translating and not rotating:
            self.anchor = None
            self.unacknowledged = None
            return ""
        if not s.walking:
            if self.unacknowledged is None:
                self.unacknowledged = now
            if now - self.unacknowledged > 1.5:
                return "底盘未切入行走模式"
        else:
            self.unacknowledged = None
        if self.anchor is None:
            self.anchor = (now, s.pose)
        then, pose = self.anchor
        moved = hypot(s.pose.x - pose.x, s.pose.y - pose.y) > 0.025
        turned = abs(wrap(s.pose.yaw - pose.yaw)) > 0.05
        if (translating and moved) or (not translating and turned):
            self.anchor = (now, s.pose)
        elif now - then > 3.0:
            return "运动无进展"
        return ""
