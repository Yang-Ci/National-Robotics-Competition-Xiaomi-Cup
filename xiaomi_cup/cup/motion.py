"""Body-frame velocity control. Only the platform controller drives joints."""

from dataclasses import replace
from math import atan2, cos, sin, sqrt

from .model import Command


def wrap(a):
    return atan2(sin(a), cos(a))


def clamp(x, limit):
    return max(-limit, min(limit, x))


def project(origin, pose, heading):
    dx, dy = pose.x - origin.x, pose.y - origin.y
    return dx * cos(heading) + dy * sin(heading), dy * cos(heading) - dx * sin(heading)


class Drive:
    def __init__(self, config):
        self.config = config
        self.last = Command()

    def stop(self, speech=""):
        self.last = replace(self.last, forward=0.0, yaw=0.0, lateral=0.0, speech=speech)
        return self.last

    def posture(self, name):
        self.last = Command(posture=name)
        return self.last

    def move(self, profile, dt, yaw, remaining=0.0, *, curvature=None, scale=1.0, lateral=0.0):
        p = self.config.profiles[profile]
        acceleration = self.config.motion.acceleration
        speed = min(p.speed, sqrt(2 * acceleration * abs(remaining)), 1.65 * abs(remaining))
        if curvature is not None:
            speed *= scale / (1.0 + 0.24 * abs(curvature))
            speed = min(speed, p.yaw_rate / max(0.01, abs(curvature)))
        else:
            speed *= max(0.0, 1 - 0.70 * abs(yaw) / p.yaw_rate)
        if remaining < 0:
            speed *= -1
        # Slew speeds on ordinary moves. Faults and loss of perception bypass the ramp.
        v = self.last.forward + clamp(speed - self.last.forward, acceleration * dt)
        if curvature is not None:
            yaw = v * curvature
        w = self.last.yaw + clamp(
            clamp(yaw, p.yaw_rate) - self.last.yaw, self.config.motion.angular_acceleration * dt
        )

        def approach(previous, desired, rate):
            if previous is None:
                return desired
            return previous + clamp(desired - previous, rate * dt)

        side = self.last.lateral + clamp(clamp(lateral, 0.08) - self.last.lateral, 0.25 * dt)
        self.last = Command(
            profile,
            clamp(v, p.speed),
            clamp(w, p.yaw_rate),
            lateral=side,
            height=approach(self.last.height, p.height, 0.09),
            pitch=approach(self.last.pitch, p.pitch, 0.40),
            lift=approach(self.last.lift, p.lift, 0.14),
        )
        return self.last
