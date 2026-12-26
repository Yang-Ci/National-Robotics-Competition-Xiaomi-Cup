"""Leg and inertial odometry. The caller can supply predicted support elevations."""

from dataclasses import dataclass
from math import atan2, cos, hypot, sin

import numpy as np


@dataclass(frozen=True)
class Travel:
    """Local leg odometry and IMU attitude. The origin resets at acquisition."""

    stamp: float
    x: float
    y: float
    yaw: float
    roll: float
    pitch: float
    height: float
    supports: int


def attitude(roll, pitch, yaw=0.0):
    a, b = cos(roll), sin(roll)
    c, d = cos(pitch), sin(pitch)
    e, f = cos(yaw), sin(yaw)
    return np.array(
        [
            [e * c, e * d * b - f * a, e * d * a + f * b],
            [f * c, f * d * b + e * a, f * d * a - e * b],
            [-d, c * b, c * a],
        ]
    )


class LegIMU:
    """Strapdown gyro, gravity initialization and rolling-pad stance odometry.

    Encoders are in FL, FR, RL, RR order. +x forward, +y left, +z up.
    Geometry and pad radius are robot calibration, not track measurements.
    """

    def __init__(self, hip, shoulder, offset, upper, lower, toe_x, pad):
        self.dims = hip, shoulder, offset, upper, lower, toe_x, pad
        self.t = self.start = None
        self.x = self.y = self.yaw = self.roll = self.pitch = 0.0
        self.vx = self.vy = 0.0
        self.feet = None
        self.supports = 0
        self.spin = None
        self.bias = np.zeros(3)
        self.visual_bias = None
        self.removed_yaw = 0.0
        self.quiet = self.calibrated = 0.0

    def gyro(self, rate, dq, dt):
        """Zero-rate updates after sustained stillness, including loading stops."""
        # No commanded velocities or phase labels. Ignore the first fraction
        # of each standstill, when the chassis may still be settling.
        if max(abs(rate)) < 0.025 and max(abs(dq)) < 0.12:
            self.quiet += dt
            if self.quiet > 0.25:
                self.calibrated = min(25.0, self.calibrated + dt)
                self.bias += (rate - self.bias) * (dt / self.calibrated)
        else:
            self.quiet = 0.0
        corrected = rate - self.bias if self.calibrated > 0.40 else rate
        # A slowly creeping foot can look still. When independent visual
        # calibration disagrees beyond 0.4 degrees per minute, use it for z.
        if (
            self.visual_bias is not None
            and abs(rate[2] - corrected[2] - self.visual_bias) > 0.00012
        ):
            corrected = corrected.copy()
            corrected[2] = rate[2] - self.visual_bias
        self.removed_yaw += (rate[2] - corrected[2]) * dt
        return corrected

    def kinematics(self, q):
        hip, shoulder, offset, upper, lower, toe_x, _ = self.dims
        result = np.empty((4, 3))
        for i in range(4):
            a, h, k = q[3 * i : 3 * i + 3]
            side = 1 if i % 2 == 0 else -1
            c, s = cos(a), sin(a)
            u, v = cos(h + k), sin(h + k)
            z = -upper * cos(h) - toe_x * v - lower * u
            result[i] = (
                (hip if i < 2 else -hip) - upper * sin(h) + toe_x * u - lower * v,
                side * (shoulder + offset * c) - z * s,
                side * offset * s + z * c,
            )
        return result

    def update(self, stamp, rate, accel, q, dq, *, levels=None, initial_tilt=None):
        """Fuse kinematics and gyro. Swing feet are excluded with a NaN level."""
        dt = stamp - self.t if self.t is not None else 0.0
        if not 0.0 <= dt <= 0.05 or not np.isfinite(np.r_[stamp, rate, accel, q, dq]).all():
            raise ValueError("IMU 或关节数据异常")
        rate = self.gyro(rate, dq, dt)
        if self.t is None:
            ax, ay, az = accel
            # The previous gait can still be unloading a diagonal. Limit
            # single-sample gravity alignment until stationary samples arrive.
            self.start = stamp
            self.roll = max(-0.05, min(0.05, atan2(ay, az)))
            self.pitch = max(-0.05, min(0.05, atan2(-ax, hypot(ay, az))))
            if initial_tilt is not None:
                self.roll, self.pitch = initial_tilt
        else:
            gx, gy, gz = 0.5 * (self.rate + rate)
            s, c = sin(self.roll), cos(self.roll)
            dz = (gy * s + gz * c) / max(0.25, cos(self.pitch))
            self.roll += (gx + sin(self.pitch) * dz) * dt
            self.pitch += (gy * c - gz * s) * dt
            self.yaw += dz * dt
        self.t = stamp
        self.rate = rate.copy()
        R = attitude(self.roll, self.pitch, self.yaw)
        body = self.kinematics(q)
        feet = body @ R.T
        z = feet[:, 2]
        if levels is not None:
            # Express each predicted stance pad relative to its own step.
            # Swing heights must never be interpreted as ground observations.
            z = np.where(np.isfinite(levels), z - levels, np.inf)
            if not np.isfinite(z).any():
                raise ValueError("缺少支撑腿")
        # Only fit the support plane in brief four-leg stance. In diagonal
        # support it would be unobservable about the line joining the pads.
        # Startup commands stationary support for 0.68 s. Estimate the
        # loaded stance normal even when the first IMU sample was in swing.
        settling = 0.065 < stamp - self.start < 0.54
        gate, gain = (0.05, 19.0) if settling else (0.0025, 4.0)
        if z.max() - z.min() < gate and dt and (levels is None or np.ptp(levels) < 0.0001):
            self.pitch += dt * gain * ((z[0] + z[1]) - (z[2] + z[3])) / (4 * self.dims[0])
            self.roll -= (
                dt * gain * ((z[0] + z[2]) - (z[1] + z[3])) / (4 * (self.dims[1] + self.dims[2]))
            )
        pad = self.dims[-1]
        self.height = pad - 0.0004 - float(z.min())
        down = z < z.min() + 0.0026
        # Rolling contact: the sphere centre translates by omega x [0,0,r].
        da, dh, dk = dq.reshape(4, 3).T
        a = q[::3]
        spin = (np.column_stack((da, (dh + dk) * np.cos(a), (dh + dk) * np.sin(a))) + rate) @ R.T
        rolling = np.column_stack((spin[:, 1], -spin[:, 0])) * pad
        if self.feet is not None and dt:
            valid = down & self.down & (np.abs(feet[:, 2] - self.feet[:, 2]) < 0.15 * dt + 0.00012)
            if valid.sum() < 2:
                valid = down & self.down
            self.supports = int(valid.sum())
            if self.supports:
                v = (self.feet[:, :2] - feet[:, :2]) / dt + 0.5 * (rolling + self.spin)
                if levels is None:
                    dx, dy = v[valid].mean(axis=0)
                else:
                    # A just-unloaded foot can still be level with its partner.
                    # Reject its velocity when it disagrees with recent motion.
                    prior = np.array([self.vx, self.vy])
                    error = np.sum(np.square(v - prior), axis=1)
                    best = float(error[valid].min()) ** 0.5
                    use = valid & (error <= (best + 0.055) ** 2)
                    innovation = v[use].mean(axis=0) - prior
                    dx, dy = prior + innovation * min(1.0, 0.14 / max(best, 1e-6))
                self.vx += min(1.0, dt / 0.012) * (dx - self.vx)
                self.vy += min(1.0, dt / 0.012) * (dy - self.vy)
            else:
                dx, dy = self.vx, self.vy
            self.x += dt * dx
            self.y += dt * dy
        self.feet, self.down, self.spin = feet, down, rolling

    def reading(self, stamp):
        return Travel(
            stamp, self.x, self.y, self.yaw, self.roll, self.pitch, self.height, self.supports
        )
