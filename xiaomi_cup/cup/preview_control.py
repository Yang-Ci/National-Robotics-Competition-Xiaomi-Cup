"""Finite-horizon, constrained velocity MPC for a quadruped's gait interface."""

from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .ribbon import parameterize

N = 12
LOWER = np.tri(N)
DIFF = np.eye(N) - np.eye(N, k=-1)
EYE = np.eye(N)
BOX = np.vstack((EYE, DIFF))
ZERO = np.zeros_like(BOX)
BOUNDS = np.block([[BOX, ZERO], [ZERO, BOX]])


@dataclass(frozen=True)
class Limits:
    speed: float = 0.23
    turn: float = 1.10
    acceleration: float = 0.48
    angular_acceleration: float = 2.6


def constrain(H, g, lo, hi):
    """Small ADMM box QP. BOUNDS contains speeds and successive increments."""
    rho = 3.0
    A = BOUNDS
    gain = np.linalg.inv(H + rho * A.T @ A)
    u = -gain @ g
    z = np.clip(A @ u, lo, hi)
    dual = np.zeros_like(z)
    for _ in range(10):
        u = gain @ (rho * A.T @ (z - dual) - g)
        projected = A @ u + dual
        z = np.clip(projected, lo, hi)
        dual = projected - z
    return u


def horizon(path, speed, dt):
    """Linearize the planar twist model along a metric spline."""
    s, tangent = parameterize(path)
    heading = np.unwrap(np.arctan2(tangent[:, 1], tangent[:, 0]))
    turn = np.gradient(heading, s)
    bend = float(np.quantile(np.abs(turn[(s >= 0.0) & (s <= 0.36)]), 0.8))
    v = speed / (1.0 + 0.13 * min(4.0, bend))
    period = np.full(N, 0.105)
    period[0] = dt
    arc = np.cumsum(period * v)
    yaw = np.interp(arc, s, heading)
    mid = np.interp(arc - period * v * 0.5, s, heading)
    ref = np.column_stack((np.interp(arc, s, path[:, 0]), np.interp(arc, s, path[:, 1]), yaw))
    return v, bend, period, mid, ref


class MPC:
    def __init__(self, limits=Limits()):
        self.limits = limits
        self.v = self.w = 0.0
        self.plan = np.empty((0, 2))
        self.bend = 0.0

    def stop(self):
        self.v = self.w = 0.0
        self.plan = np.empty((0, 2))

    def step(self, path, dt, scale=1.0, remaining=None):
        lim = self.limits
        speed = lim.speed * scale
        if remaining is not None:
            speed = min(speed, max(0.035, 1.7 * remaining))
        v, self.bend, h, theta, ref = horizon(path, speed, dt)
        # Linearization about the tangent for each interval:
        # p += h*(t*v + normal*v_ref*(heading-theta)), heading += h*omega.
        T = LOWER * h
        mid = T - 0.5 * np.diag(h)
        c, s = np.cos(theta), np.sin(theta)
        Mx = np.column_stack((T * c, (T * (-v * s)) @ mid))
        My = np.column_stack((T * s, (T * (v * c)) @ mid))
        Ma = np.column_stack((np.zeros_like(T), T))
        G = np.vstack((Mx, My, Ma))
        goal = np.r_[ref[:, 0] - T @ (v * s * theta), ref[:, 1] + T @ (v * c * theta), ref[:, 2]]
        q = np.repeat([56.0, 130.0, 3.8], N)
        q[N - 1 :: N] *= 3.0
        diag = np.repeat([4.0, 0.095], N)
        zero = np.zeros_like(DIFF)
        diff = np.block([[DIFF, zero], [zero, DIFF]])
        smooth = np.repeat([1.6, 0.21], N)
        last = np.zeros(2 * N)
        last[::N] = self.v, self.w
        H = (G.T * q) @ G + np.diag(diag) + (diff.T * smooth) @ diff
        g = -(
            G.T @ (q * goal) + diag * np.r_[np.full(N, v), np.zeros(N)] + diff.T @ (smooth * last)
        )
        rate = lim.acceleration * h
        spin = lim.angular_acceleration * h
        lo = np.r_[np.zeros(N), -rate, np.full(N, -lim.turn), -spin]
        hi = np.r_[np.full(N, lim.speed), rate, np.full(N, lim.turn), spin]
        lo[[N, 3 * N]] += last[::N]
        hi[[N, 3 * N]] += last[::N]
        u = constrain(H, g, lo, hi)
        # A finite iteration budget can leave small constraint residuals. Apply
        # the full hard envelope again to the command actually sent to the gait.
        x = y = a = 0.0
        plan = []
        v, w = self.v, self.w
        for i in range(N):
            v = min(lim.speed, v + rate[i], max(0.0, v - rate[i], u[i]))
            w = min(lim.turn, w + spin[i], max(-lim.turn, w - spin[i], u[N + i]))
            if i == 0:
                self.v, self.w = float(v), float(w)
            x += h[i] * v * cos(a + w * h[i] * 0.5)
            y += h[i] * v * sin(a + w * h[i] * 0.5)
            a += w * h[i]
            plan.append([x, y])
        self.plan = np.asarray(plan)
        return self.v, self.w
