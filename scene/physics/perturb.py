"""Optional reproducible sensor perturbations, not measurements of a specific dog."""

import cv2
import numpy as np


class Noise:
    def __init__(self, seed):
        inertial, camera = np.random.SeedSequence(seed).spawn(2)
        self.imu = np.random.default_rng(inertial)
        self.rng = np.random.default_rng(camera)
        self.spread = np.repeat([0.003, 0.035, 0.00025, 0.009], [3, 3, 12, 12])
        self.bias = np.zeros(30)
        self.bias[:3] = self.imu.uniform(-0.0008, 0.0008, 3)
        self.bias[6:18] = self.imu.uniform(-0.0006, 0.0006, 12)
        self.gain = self.rng.uniform(0.78, 0.92)

    def joints(self, values):
        return values + self.bias + self.imu.normal(0.0, self.spread)

    def color(self, bgr):
        blurred = cv2.GaussianBlur(bgr, (5, 5), 1.1)
        dim = cv2.convertScaleAbs(blurred, alpha=self.gain, beta=3.0)
        ok, buf = cv2.imencode(".jpg", dim, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if not ok:
            raise RuntimeError("传感器扰动编码失败")
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)

    def depth(self, depth):
        # Spatially correlated 5 mm depth noise and missing samples.
        h, w = depth.shape
        delta = self.rng.normal(0.0, 0.005, (h // 4, w // 4)).astype(np.float32)
        delta[self.rng.random(delta.shape) < 0.02] = np.nan
        return depth + cv2.resize(delta, (w, h), interpolation=cv2.INTER_NEAREST)
