"""Browser entry point. Share the same World, feedback, camera and mission controller."""

import json
from base64 import b64encode
from pathlib import Path
from types import SimpleNamespace

import cv2
import front
import numpy as np
from js import cupEngine
from physics.dashboard import PRESETS, Dashboard, Start
from physics.robot import cargo_inertia
from physics.runtime import World

from . import bindings as mj


class BrowserWorld(World):
    @staticmethod
    def cards(problem):
        names = {"A": f"A-{problem.a}", "B": f"B-{problem.b}", "arrow": problem.arrow}
        return {
            key: b64encode(Path(name + ".png").read_bytes()).decode("ascii")
            for key, name in names.items()
        }

    def build_plant(self, p, loaded, full, layout):
        self.m = mj.BrowserModel(p, loaded)
        self.d = mj.MjData(self.m)
        self.cam = self.m.camera("front_rgb").id
        self.sensor = None
        self.bgr = np.empty((front.HEIGHT, front.WIDTH, 3), dtype=np.uint8)
        self.depth = np.empty((front.HEIGHT, front.WIDTH), dtype=np.float32)

    def load(self, filled):
        mass, z, tensor = cargo_inertia(filled)
        self.m.native.payload(self.bin_id, mass, z, *tensor)
        self.robot.walk.mass = mj.mj_getTotalmass(self.m)
        self.robot.walk.weight = self.robot.walk.mass * 9.81
        mj.mj_forward(self.m, self.d)

    def render_sensor(self):
        cupEngine.expose(self.d.native, self.cam, self.bgr, self.depth)
        return self.bgr

    def render_depth(self):
        return self.depth

    def close(self):
        self.m.native.close()


class Console(Dashboard):
    world_type = BrowserWorld
    last_camera = None

    def select(self, name):
        if name not in PRESETS:
            raise ValueError("未知机位")
        self.view = name
        self.camera = SimpleNamespace()
        self.azimuth, self.camera.elevation, self.camera.distance = PRESETS[name]

    def make_renderer(self, world):
        # The outside view lives on the main thread and does not feed the pilot.
        return None

    def store_image(self, rgb):
        cupEngine.preview(rgb)

    def emit(self):
        state = self.snapshot()
        d = self.world.d
        w = self.world
        state.update(
            bodies=np.column_stack((d.xpos, d.xquat)).ravel().tolist(),
            toes=d.site_xpos[w.robot.walk.toes].ravel().tolist(),
            orbit=[self.azimuth, self.camera.elevation, self.camera.distance],
            simTime=d.time,
            samples=w.eyes.samples,
            sensorPose=self.last_camera if w.eyes.key is w.session.control.step else None,
            footprint=self.frustum.tolist() if self.frustum is not None and state["lane"] else None,
            depthUsed=w.eyes.depth is not None and w.eyes.key is w.session.control.step,
        )
        return json.dumps(state, ensure_ascii=False, allow_nan=False, separators=(",", ":"))

    def inspect_exposure(self, world, kind):
        super().inspect_exposure(world, kind)
        d, i = world.d, world.cam
        self.last_camera = [*d.cam_xpos[i], *d.cam_xmat[i]]


desk = None
cv2.setNumThreads(1)


def invoke(payload, steps=0, render=True):
    """Run the physics clock independently of observer frame rate."""
    global desk
    if payload:
        cmd = json.loads(payload)
        if desk is None:
            desk = Console(Start.parse(cmd["options"]))
            desk.playing = cmd.get("play", False)
        else:
            desk.command(cmd)
    if steps:
        desk.advance(steps)
    if render or not desk.playing:
        return desk.emit()
    return ""
