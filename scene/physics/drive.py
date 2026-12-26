"""Footstep planning and joint torque feedback. No root forces or position servos."""

from dataclasses import replace
from math import acos, atan2, cos, hypot, sin, sqrt

import numpy as np

from cup.survey import Alignment

from .engine import MotorPort, mj
from .feedback import Feedback
from .robot import DT, FOOT, HIP, LEGS, LIMIT, LOWER, OFFSET, SHOULDER, TOE_X, UPPER

L2 = hypot(TOE_X, LOWER)
BIAS = atan2(TOE_X, LOWER)
WRIST = SHOULDER + OFFSET
NOMINAL = [(f * HIP, s * WRIST) for _, f, s in LEGS]


def clamp(x, lo, hi):
    return min(hi, max(lo, x))


def ease(x):
    t = clamp(x, 0.0, 1.0)
    return t * t * t * (10 + t * (6 * t - 15))


def solve(i, x, y, z):
    _, front, side = LEGS[i]
    x -= front * HIP
    y -= side * SHOULDER
    offset = side * OFFSET
    drop = sqrt(max(0.0001, y * y + z * z - offset * offset))
    roll = atan2(offset * z + drop * y, offset * y - drop * z)
    bend = acos(clamp((x * x + drop * drop - UPPER**2 - L2**2) / (2 * UPPER * L2), -1.0, 1.0))
    hip = atan2(-x, drop) + atan2(L2 * sin(bend), UPPER + L2 * cos(bend))
    return (clamp(roll, -0.665, 0.665), clamp(hip, -0.95, 2.75), clamp(BIAS - bend, -2.523, -0.532))


def yaw_of(d):
    w, x, y, z = d.qpos[3:7]
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def toe_solutions(feet, centre, yaw, pitch):
    c = cos(yaw)
    s = sin(yaw)
    cp = cos(pitch)
    sp = sin(pitch)
    x, y, z = centre
    result = []
    for i, (a, b, h) in enumerate(feet):
        dx = a - x
        dy = b - y
        dh = h - z
        px = dx * c + dy * s
        result.extend(solve(i, px * cp - dh * sp, dy * c - dx * s, px * sp + dh * cp))
    return np.array(result)


def flat(x, y):
    return 0.0


def rough(x, y):
    return -3.27 < x < 1.34 and -1.5 < y < -0.5


def foothold(x, y, forward):
    """Keep pads off the stone lips. The shin needs extra clearance behind."""
    if not rough(x, y):
        return x
    center = 0.75 - min(7, max(0, round((0.75 - x) * 2))) * 0.5
    side = 1 if x > center else -1
    border = center + side * 0.15
    local = (x - border) * side
    edge = 0.078 if side * forward > 0 else 0.032
    if -0.029 < local < edge:
        # Prefer the top while the landing is just beyond the lip. Jumping
        # to the far side of the shin clearance band too early can unload
        # both rear legs at once. The extra 24 mm is within a half-stride.
        return border + side * (edge if local > 0.024 else -0.029)
    return x


class Walk:
    """The commanded pose is only used to solve leg angles. MuJoCo moves the body."""

    def __init__(
        self, m, d, x, y, yaw, height=0.244, ground=flat, noise=None, spawn_error=(0.0, 0.0)
    ):
        # All targets and feedback below live in an odometry frame. Only the
        # terrain lookup uses the (correctable) transform to the survey.
        self.alignment = Alignment(x, y, yaw)
        self.terrain = ground
        self.ground = self.elevation
        self.lane_origin = None
        self.x = self.y = self.yaw = 0.0
        self.height, self.pitch = height, 0.0
        self.clock = 0.0
        self.stride = [None] * 4
        self.running = False
        self.mass = mj.mj_getTotalmass(m)
        self.weight = self.mass * 9.81
        self.toes = [m.site(name + "_toe").id for name, *_ in LEGS]
        self.kp = np.tile([73.0, 84.0, 70.0], 4)
        self.kd = np.tile([1.65, 1.85, 1.45], 4)
        self.speed = np.zeros(12)
        self.feet = [self.plant(i, 0, 0, 0, 0) for i in range(4)]
        # A stage can start with front paws already on the mat and the rear
        # paws still on the downhill. Match the standing reference *before*
        # settling, so the legs never have to kick the body into the grade.
        ground_z, self.pitch = self.support_plane(1.0, 0.0)
        if rough(x, y):
            self.height = 0.248
        z = ground_z + self.height
        self.q = toe_solutions(self.feet, (0, 0, z), 0, self.pitch)
        # One initial condition. Every subsequent step is unconstrained forward dynamics.
        self.feedback = Feedback(m, self.pitch)
        self.port = MotorPort(m, d, (x, y, z, yaw), self.pitch, self.q, spawn_error, noise)

    def elevation(self, x, y):
        return self.terrain(*self.alignment.xy(x, y))

    def location(self, stamp):
        return self.alignment.locate(self.feedback.legs.reading(stamp))

    def support_plane(self, c, s):
        if self.ground is flat or rough(*self.alignment.xy(self.x, self.y)):
            return 0.0, 0.0
        x, y = self.x, self.y
        h0 = self.ground(x, y)
        h1 = self.ground(x + HIP * c, y + HIP * s)
        h2 = self.ground(x - HIP * c, y - HIP * s)
        return 0.5 * h0 + 0.25 * (h1 + h2), -atan2(h1 - h2, 2 * HIP)

    def plant(self, i, lead, v, w, r):
        yaw = self.yaw + lead * r
        c = cos(yaw)
        s = sin(yaw)
        a, b = NOMINAL[i]
        a += lead * v
        b += lead * w
        x = self.x + c * a - s * b
        y = self.y + s * a + c * b
        if self.ground is not flat:
            a, b = self.alignment.xy(x, y)
            correction = foothold(a, b, cos(yaw + self.alignment.angle)) - a
            x += self.alignment.c * correction
            y -= self.alignment.s * correction
        return x, y, self.ground(x, y) + FOOT - 0.0005

    def sensor_mode(self, enabled):
        """The stripe pilot gets fresh local odometry with no course reference."""
        if enabled == (self.lane_origin is not None):
            return
        est = self.feedback.legs
        self.lane_origin = (est.x, est.y, est.yaw) if enabled else None
        self.ground = flat if enabled else self.elevation

    def travel(self, stamp):
        t = self.feedback.legs.reading(stamp)
        if self.lane_origin is None:
            return t
        x, y, yaw = self.lane_origin
        dx, dy = t.x - x, t.y - y
        c, s = cos(yaw), sin(yaw)
        return replace(t, x=c * dx + s * dy, y=c * dy - s * dx, yaw=t.yaw - yaw)

    def estimate(self):
        levels = None
        if self.ground is not flat:
            levels = np.array(
                [
                    foot[2] - FOOT + 0.0005 if stride is None else np.nan
                    for foot, stride in zip(self.feet, self.stride)
                ]
            )
        return self.feedback.read(*self.port.read(), levels)

    def plan(self, dt, cmd, d):
        v, w, r = cmd.forward, cmd.lateral, cmd.yaw
        c, s = cos(self.yaw), sin(self.yaw)
        self.x += dt * (c * v - s * w)
        self.y += dt * (s * v + c * w)
        self.yaw += dt * r
        # Bound the tracking error instead of winding up against a barrier.
        self.x = d.qpos[0] + clamp(self.x - d.qpos[0], -0.032, 0.032)
        self.y = d.qpos[1] + clamp(self.y - d.qpos[1], -0.032, 0.032)
        actual = yaw_of(d)
        self.yaw = actual + clamp(
            atan2(sin(self.yaw - actual), cos(self.yaw - actual)), -0.115, 0.115
        )
        lying = cmd.posture == "lie"
        target = 0.126 if lying else (cmd.height if cmd.height is not None else 0.245)
        stones = transition = False
        if self.ground is not flat:
            east, north = self.alignment.xy(self.x, self.y)
            stones = rough(east, north)
            transition = (
                cmd.profile == "crawl"
                and cos(self.yaw + self.alignment.angle) > 0
                and -3.60 < east < -3.25
            )
        if stones or transition:
            target = 0.248
        self.height += clamp(target - self.height, -0.11 * dt, 0.11 * dt)
        ground_z, grade = self.support_plane(c, s)
        pitch = (cmd.pitch or 0) + grade
        self.pitch += clamp(pitch - self.pitch, -1.2 * dt, 1.2 * dt)
        self.z = ground_z + self.height
        moving = hypot(v, w) + 0.20 * abs(r) > 0.005
        low = self.height < 0.18
        if stones:
            period, flight, swing_height = 0.41, 0.39, 0.022
        elif low:
            # Short strides keep the deeply flexed knees away from their
            # travel limit and increase the overlap of the support pairs.
            period, flight, swing_height = 0.415, 0.30, 0.011
        elif cmd.profile == "bay" and v < 0:
            # Reverse with less leg travel and more overlap between diagonals.
            # Tall, long backward swings can amplify roll during lateral alignment.
            period, flight, swing_height = 0.38, 0.285, 0.016
        else:
            period, flight = 0.415, 0.34
            swing_height = clamp(cmd.lift or 0.035, 0.019, 0.055) if moving else 0.018
        # A turn can begin before the previous diagonal has landed. Preserve
        # phase in that case to avoid unloading all four feet together.
        if not self.running and moving and not any(self.stride):
            self.clock = 0.0
        self.running = moving
        supports = []
        for i in range(4):
            phase = (self.clock + (0, 0.5, 0.5, 0)[i]) % 1.0
            active = self.stride[i]
            if active is None:
                if d.site_xpos[self.toes[i], 2] < self.feet[i][2] + 0.009:
                    # During support the ground, not the last commanded step,
                    # determines the foot anchor. This also accounts for slip.
                    a, b = d.site_xpos[self.toes[i], :2]
                    level = self.feet[i][2] if stones else self.ground(a, b) + FOOT - 0.0005
                    self.feet[i] = (a, b, level)
                other_pair = (1, 0, 0, 1)[i]
                paired = (3, 2, 1, 0)[other_pair]
                supported = self.stride[other_pair] is None and self.stride[paired] is None
                # Finish a committed swing, then keep all feet planted at a
                # stop. Pitching the camera changes the desired foot geometry
                # but is not a request for another diagonal stride.
                if moving and phase < 0.055 and supported:
                    self.stride[i] = active = (
                        0.0,
                        self.feet[i],
                        self.plant(i, period * (1 + flight) / 2, v, w, r),
                        period * flight,
                        swing_height,
                    )
            load = 1.0
            if active is not None:
                elapsed, start, end, duration, lift = active
                elapsed += dt
                t = clamp(elapsed / duration, 0, 1)
                step = end[2] - start[2]
                u = ease((t - 0.15) / 0.70) if stones and abs(step) > 0.025 else ease(t)
                x = start[0] + (end[0] - start[0]) * u
                y = start[1] + (end[1] - start[1]) * u
                z = start[2] + (end[2] - start[2]) * u + 16 * t * t * (1 - t) ** 2 * lift
                if stones and abs(step) > 0.025:
                    z = (
                        start[2]
                        + step * ease(t / 0.5 if step > 0 else (t - 0.5) / 0.5)
                        + 16 * t * t * (1 - t) ** 2 * lift
                    )
                self.feet[i] = x, y, z
                self.stride[i] = None if t >= 1 else (elapsed, start, end, duration, lift)
                load = 1.0 - ease(min(t, 1 - t) / 0.15)
            supports.append(load * (1.085 if i < 2 else 0.915))
        self.clock += dt / period
        return supports

    def torques(self, cmd, n):
        """Use only the kinematic copy reconstructed from the latest packet."""
        dt = DT * n
        d = self.estimate()
        supports = self.plan(dt, cmd, d)
        c, s = cos(self.yaw), sin(self.yaw)
        vx = cmd.forward * c - cmd.lateral * s
        vy = cmd.forward * s + cmd.lateral * c
        kd = 0.016 if self.height < 0.18 else 0.043
        balance_x = self.x + clamp((vx - d.qvel[0]) * kd, -0.009, 0.009)
        balance_y = self.y + clamp((vy - d.qvel[1]) * kd, -0.009, 0.009)
        q = toe_solutions(self.feet, (balance_x, balance_y, self.z), self.yaw, self.pitch)
        self.speed += min(1.0, dt / 0.014) * ((q - self.q) / dt - self.speed)
        self.q = q
        low = self.height < 0.18
        tau = (
            self.kp * (0.73 if low else 1.0) * (q - d.qpos[7:])
            + self.kd * ((0.50 if low else 0.8) * self.speed - d.qvel[6:])
            + d.qfrc_bias[6:]
        )
        # Gravity compensation and a vertical support wrench through each
        # loaded toe. Only motor torques can be applied to the robot.
        share = self.weight / max(0.01, sum(supports))
        for i, site in enumerate(self.toes):
            load = supports[i] * share
            if load <= 0:
                continue
            x, y = d.site_xpos[site, :2]
            j = i * 3
            for k in range(j, j + 3):
                tau[k] -= load * (
                    d.xaxis[k + 1, 0] * (y - d.xanchor[k + 1, 1])
                    - d.xaxis[k + 1, 1] * (x - d.xanchor[k + 1, 0])
                )
        return np.clip(tau, -LIMIT, LIMIT)

    def advance(self, cmd, dt=0.05):
        ticks = round(dt / DT)
        for i in range(0, ticks, 2):
            n = min(2, ticks - i)
            self.port.actuate(self.torques(cmd, n), n)
        self.estimate()
