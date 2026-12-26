"""Reproducible closed-loop test of the RGB -> perception -> motion pipeline."""

import argparse
from dataclasses import dataclass, replace
from math import cos, sin

import cv2
import numpy as np

from .config import load_config
from .controller import Controller
from .lane import pixels
from .model import Pose, Sample
from .route import RIGHT, Step
from .sim import Plant
from .trajectory import Curve
from .vision import observe


class Scene:
    """Synthetic pinhole camera over the surveyed track. No controller state is used."""

    def __init__(self, config, reverse=False, shift=0.0, seed=42):
        self.camera = config.camera
        self.rng = np.random.default_rng(seed)
        path = Curve(config, Pose(0.0, shift, 0.0), 0.0, reverse)
        self.xy, self.normal = path.xy, path.normals
        self.borders = [
            self.xy[:, None, :]
            + sign * self.normal[:, None, :] * np.array([0.30, 0.40])[None, :, None]
            for sign in (-1, 1)
        ]

    def image(self, pose, missing=0, noise=False):
        h, w = 240, 320
        bgr = np.full((h, w, 3), 30, np.uint8)
        c, s = cos(pose.yaw), sin(pose.yaw)
        for side, border in zip((-1, 1), self.borders):
            if side == missing:
                continue
            xy = (border - [pose.x, pose.y]) @ np.array([[c, -s], [s, c]])
            # Join adjacent points on the inner and outer stripe boundaries.
            good = np.where((xy[:, :, 0] > 0.26).all(axis=1) & (xy[:, :, 0] < 2.5).all(axis=1))[0]
            for idx in np.split(good, np.flatnonzero(np.diff(good) > 1) + 1):
                if len(idx) < 2:
                    continue
                strip = np.vstack((xy[idx, 0], xy[idx[::-1], 1]))
                u, v, _ = pixels(self.camera, strip[:, 0], strip[:, 1], w, h)
                cv2.fillPoly(bgr, [np.int32(np.c_[u, v])], (5, 195, 220))
        if noise:
            # Yellow dust, partial shadows, random occlusions.
            y = self.rng.integers(0, h, 220)
            x = self.rng.integers(0, w, 220)
            bgr[y, x] = (0, 225, 225)
            col = int(self.rng.integers(0, w - 20))
            bgr[:, col : col + 20] //= 2
            cv2.circle(bgr, (w // 2, h // 2), 8, (0, 225, 225), -1)
        return bgr

    def distance(self, pose):
        return float(np.min(np.linalg.norm(self.xy - [pose.x, pose.y], axis=1)))


@dataclass(frozen=True)
class Metrics:
    seconds: float
    max_error: float
    rms_error: float
    paired: int
    single: int
    lost: int


def trial(config, reverse=False, noise=True, shift=0.04, dt=0.08, seed=42):
    scene = Scene(config, reverse, shift, seed)
    plant = Plant(1, 1, "left", pose=Pose(0.0, 0.0, RIGHT if reverse else 0.0))

    def segment():
        yield Step("curve", "test", RIGHT if reverse else 0.0, profile="curve", timeout=150.0)

    controller = Controller(config, 0.0)
    controller.plan = segment()
    controller.step = next(controller.plan)
    controller.reference = 0.0
    errors = []
    lost = paired = single = 0
    for i in range(int(151 / dt)):
        now = i * dt
        missing = 1 if noise and 5.0 <= now < 5.6 else 0
        rgb = scene.image(plant.pose, missing, noise)
        v = observe("curve", rgb, now, config.camera, probe=controller.probe)
        if v.offset is None:
            lost += 1
        elif v.paired:
            paired += 1
        else:
            single += 1
        pose = plant.pose
        if noise:
            dx, dy, dyaw = scene.rng.normal(0.0, (0.002, 0.002, 0.004))
            pose = Pose(pose.x + dx, pose.y + dy, pose.yaw + dyaw)
        command = controller.tick(now, Sample(pose, now, now, vision=v))
        if controller.error:
            raise RuntimeError(
                f"{controller.error} t={now:.2f}, s={controller.curve.remaining:.2f} remaining, {v}"
            )
        if controller.done:
            break
        if noise:
            command = replace(command, forward=command.forward * 0.97, yaw=command.yaw * 1.02)
        plant.advance(command, dt)
        errors.append(scene.distance(plant.pose))
    if not controller.done:
        raise RuntimeError("curve did not complete")
    return Metrics(
        now, max(errors), float(np.sqrt(np.mean(np.square(errors)))), paired, single, lost
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config")
    args = parser.parse_args()
    config = load_config(args.config)
    for reverse in (False, True):
        for noise in (False, True):
            print(
                "return" if reverse else "outbound",
                "noise" if noise else "clean",
                trial(config, reverse, noise, shift=0.04 if noise else 0.0),
            )


if __name__ == "__main__":
    main()
