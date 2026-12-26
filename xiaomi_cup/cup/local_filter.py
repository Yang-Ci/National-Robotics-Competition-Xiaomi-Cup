"""Local leg/gyro prediction with point-to-line visual EKF corrections."""

from math import cos, sin

import cv2
import numpy as np


def rotation(a):
    c, s = cos(a), sin(a)
    return np.array([[c, -s], [s, c]])


def nearest(p, cloud):
    distances, indices = cv2.batchDistance(
        np.ascontiguousarray(p, np.float32),
        np.ascontiguousarray(cloud, np.float32),
        cv2.CV_32F,
        normType=cv2.NORM_L2,
        K=1,
    )
    return distances[:, 0], indices[:, 0]


class LocalFilter:
    """SE(2) relative to acquisition, never fixed to a surveyed frame."""

    def __init__(self):
        self.state = np.zeros(3)
        self.P = np.diag([0.002, 0.002, 0.002]) ** 2
        self.last = None
        self.distance = 0.0
        self.updates = 0
        self.matches = 0
        self.edges = []

    @property
    def R(self):
        return rotation(self.state[2])

    def body(self, points):
        return (points - self.state[:2]) @ self.R

    def world(self, points):
        return points @ self.R.T + self.state[:2]

    def predict(self, travel):
        prev, self.last = self.last, travel
        if prev is None:
            return
        dt = travel.stamp - prev.stamp
        if not 0.0 < dt <= 0.25:
            raise ValueError("里程计时间异常")
        step = rotation(self.state[2] - prev.yaw) @ np.array([travel.x - prev.x, travel.y - prev.y])
        length = float(np.linalg.norm(step))
        da = travel.yaw - prev.yaw
        if length > 0.04 + dt * 1.0 or abs(da) > 0.09 + 2.0 * dt:
            raise ValueError("里程计发生跳变")
        self.distance += length
        self.state[:2] += step
        self.state[2] += da
        F = np.array([[1, 0, -step[1]], [0, 1, step[0]], [0, 0, 1]])
        q = (dt * 0.003**2 + length * 0.012**2) * (1 if travel.supports >= 2 else 5)
        self.P = F @ self.P @ F.T + np.diag([q, q, dt * 0.003**2 + abs(da) * 0.007**2])

    def correct(self, edges):
        """One information-form update with the prior linearized at prediction.

        Local, recently seen road boundaries serve as noisy observations. A
        straight edge constrains normal motion but cannot constrain along-track
        translation. Cap the weight of correlated pixels from one exposure.
        """
        self.matches = 0
        if not len(edges):
            return
        if self.edges:
            ref = np.vstack(self.edges)
            pts = edges[:, :2] @ self.R.T
            normals = edges[:, 2:] @ self.R.T
            world = pts + self.state[:2]
            d, idx = nearest(world, ref[:, :2])
            targets = ref[idx, :2]
            n = ref[idx, 2:]
            r = np.sum(n * (targets - world), axis=1)
            ok = (d < 0.048) & (np.abs(r) < 0.024) & (np.sum(n * normals, axis=1) > 0.95)
            self.matches = int(ok.sum())
            if self.matches >= 6:
                H = np.column_stack((n, pts[:, 0] * n[:, 1] - pts[:, 1] * n[:, 0]))[ok]
                weight = min(1.0, 12 / self.matches) / 0.011**2
                info = np.linalg.inv(self.P) + weight * H.T @ H
                self.P = np.linalg.inv(info)
                self.state += self.P @ (weight * H.T @ r[ok])
                self.updates += 1
        self.edges.append(np.column_stack((self.world(edges[:, :2]), edges[:, 2:] @ self.R.T))[::2])
        self.edges = self.edges[-7:]
