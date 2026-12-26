"""Post-process logged joint states with observer cameras on a display-only MuJoCo model."""

from math import cos, degrees, sin

import cv2
import mujoco as mj
import numpy as np
from physics.field import compile_field


def ease(t):
    t = max(0.0, min(t, 1.0))
    return t * t * (3.0 - 2.0 * t)


def smooth(values, sigma):
    radius = int(3 * sigma)
    filt = np.exp(-0.5 * (np.arange(-radius, radius + 1) / sigma) ** 2)
    return np.convolve(np.pad(values, radius, mode="edge"), filt / filt.sum(), mode="valid")


def shot(stage, progress, t, yaw):
    """Azimuth, elevation, radius and forward lead, in degrees and metres.

    These camera cues refer only to the captured default problem. Times
    are local to each chapter. All cameras share the same physics clock.
    """
    a = ease(progress)
    if stage == 1:
        return (224 - 46 * a, -14 - 18 * a, 1.20 + 1.04 * a, 0.09)
    if stage == 2:
        if t < 2.4:
            return (11, -18, 2.1, 0.49)
        if 12.0 < t < 20.0:
            return (46 - 18 * a, -56, 1.36, 0.02)
        return (64 - 33 * a, -29 - 6 * a, 1.87 - 0.22 * a, 0.09)
    if stage in (3, 12):
        if progress < 0.19:
            return (yaw + 137, -24, 1.50, 0.05)
        if progress < 0.47:
            return (yaw + 22, -30, 1.97, 0.30)
        if progress < 0.69:
            return (90, -74, 3.10, 0.08)
        if progress < 0.87:
            return (yaw - 124, -20, 1.43, 0.04)
        return (yaw - 24, -32, 2.10, 0.25)
    if stage == 4:
        return (159 - 38 * a, -23, 2.04, 0.29)
    if stage == 5:
        if 10 < t < 20:
            return (104 - 34 * a, -13, 1.14, 0.025)
        return (126 - 60 * a, -20, 1.53, 0.11)
    if stage == 6:
        if 14.5 < t <= 20.95:
            return (174, -9, 1.54, 0.18)
        if 20.95 < t < 26.8:
            return (7, -10, 1.55, 0.07)
        if t > 33:
            return (51, -38, 2.34, 0.05)
        return (94 - 34 * a, -17, 1.91, 0.075)
    if stage == 7:
        if t < 3.1:
            return (166, -15, 1.7, 0.23)
        if 22 < t < 31:
            return (221, -55, 1.42, 0.025)
        return (213 + 20 * a, -29, 1.76, 0.14)
    if stage == 8:
        if 23 < t < 32:
            return (127, -54, 1.42, 0.04)
        if t > 38:
            return (164, -38, 2.15, 0.05)
        return (127 + 22 * a, -30, 1.8, 0.12)
    if stage == 9:
        return (141 - 30 * a, -39, 2.31, 0.10)
    if stage == 10:
        # Keep the lamp support poles away from the dog at the crossing.
        if t < 14.6:
            return (62 - 17 * ease(t / 14.6), -18, 2.03, 0.20)
        if t < 20:
            return (4, -19, 1.9, 0.16)
        return (113 - 18 * a, -19, 1.96, 0.14)
    if stage == 11:
        if 7.5 < t < 16.5:
            return (88, -14, 1.53, 0.06)
        return (58 + 66 * a, -19, 1.88, 0.10)
    if stage == 13:
        if 15 < t < 22:
            return (51, -56, 1.42, 0.02)
        return (29 + 32 * a, -28, 1.86, 0.09)
    return (184 + 42 * a, -36 + 19 * a, 2.34 - 0.95 * a, 0.035)


class Cinematographer:
    def __init__(self, poses, meta, width=1280, height=720):
        self.track = poses
        self.meta = meta
        self.starts = [p["first"] for p in meta["phases"]] + [len(poses)]
        self.eye = np.column_stack([smooth(x, 5) for x in poses[:, :3].T])
        qw, qx, qy, qz = poses[:, 3:7].T
        theta = np.unwrap(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        self.yaw = smooth(theta, 6)
        self.model = compile_field(loaded=False)
        self.payload = self.model.geom("balls").id
        self.data = mj.MjData(self.model)
        self.camera = mj.MjvCamera()
        self.renderer = mj.Renderer(self.model, height=height, width=width, max_geom=2500)

    def frame(self, tick):
        row = self.meta["rows"][tick]
        i = row["phase"]
        elapsed = tick - self.starts[i]
        progress = elapsed / (self.starts[i + 1] - self.starts[i])
        yaw = self.yaw[tick]
        az, el, distance, lead = shot(i + 1, progress, elapsed / self.meta["fps"], degrees(yaw))
        m, d, c = self.model, self.data, self.camera
        # Only the display copy receives recorded configurations. The controller
        # is absent during this pass. Movement was solved during capture.
        m.geom_rgba[self.payload, 3] = float(row["loaded"])
        d.qpos[:] = self.track[tick]
        mj.mj_forward(m, d)
        c.azimuth = az
        c.elevation = el
        c.distance = distance
        c.lookat[:] = self.eye[tick]
        c.lookat[:2] += np.array([cos(yaw), sin(yaw)]) * lead
        c.lookat[2] = max(0.18, c.lookat[2] - 0.02)
        if el < -63:
            c.lookat[1] *= 0.7
        self.renderer.update_scene(d, camera=c)
        if el < -63:
            scene = self.renderer.scene
            for light in scene.lights[: scene.nlight]:
                light.diffuse[:] *= 0.48 if light.headlight else 0.7
                light.specular[:] *= 0.4
        return cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)

    def close(self):
        self.renderer.close()
