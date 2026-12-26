"""Camera controls and telemetry. The only simulation clock is MuJoCo time."""

import json
import struct
from dataclasses import asdict, dataclass
from math import atan2, cos, degrees, hypot, isfinite, sin

import cv2
import numpy as np
from simulator import DT, Problem

from .drive import yaw_of
from .engine import foot_loads, mj
from .paint import LAYOUTS
from .runtime import DEFAULT, EXPOSURE_TICKS, World, blind_distance, close_renderer, footprint


@dataclass(frozen=True)
class Start:
    problem: Problem = DEFAULT
    start: int = 2
    single: bool = True
    seek: bool = True
    manual: bool = False
    layout: str = "standard"
    perturbation: str = "none"

    @classmethod
    def parse(cls, options):
        if not isinstance(options, dict):
            raise ValueError("请先选择题目")
        p = Problem(**options["problem"])
        spec = cls(
            p,
            options["start"],
            options["single"],
            options.get("seek", False),
            options["manual"],
            options.get("layout", "standard"),
            options.get("perturbation", "none"),
        )
        if (
            spec.layout not in LAYOUTS
            or spec.perturbation not in ("none", "first", "second")
            or type(p.a) is not int
            or type(p.b) is not int
            or type(spec.start) is not int
            or not 0 <= spec.start < 14
            or any(type(x) is not bool for x in (spec.manual, spec.seek, spec.single))
            or spec.seek
            and spec.start not in (2, 11)
        ):
            raise ValueError("无效的起跑设置")
        return spec


# Orbit azimuth in MuJoCo refers to the look direction, in degrees.
PRESETS = {
    "follow": (135, -20, 1.49),
    "detail": (141, -15, 1.075),
    "behind": (0, -20, 1.92),
    "above": (90, -82, 4.9),
    "plan": (90, -89.99, 16.15),
}


def encoded(ext, bgr, *options):
    ok, buf = cv2.imencode(ext, bgr, list(options))
    if not ok:
        raise RuntimeError("图像编码失败")
    return buf.tobytes()


def projection(renderer):
    """Perspective from the current MuJoCo GL frustum, including principal offsets."""
    left, right = renderer.scene.camera
    eye = (left.pos.astype(float) + right.pos) * 0.5
    forward, up = left.forward.astype(float), left.up.astype(float)
    scale = renderer.height / (left.frustum_top - left.frustum_bottom)
    fx = scale * left.frustum_near
    cx = renderer.width * 0.5 - scale * left.frustum_center
    cy = scale * left.frustum_top
    matrix = np.array([fx * np.cross(forward, up) + cx * forward, cy * forward - fx * up, forward])
    return matrix, eye


def overlay_pixels(renderer, ground):
    """Project world points into the observer without painting the sensor image."""
    if ground is None:
        return None
    projection_matrix, eye = projection(renderer)
    uv = (ground - eye) @ projection_matrix.T
    if min(uv[:, 2]) <= renderer.scene.camera[0].frustum_near:
        return None
    return (uv[:, :2] / uv[:, 2:]).round(2).tolist()


def ground_map(renderer, origin):
    """Both directions between a pixel and metres on z=0 about the lens footprint."""
    matrix, eye = projection(renderer)
    axes = np.eye(3)
    axes[:, 2] = origin - eye
    direct = matrix @ axes
    if abs(np.linalg.det(direct)) < 1e-7:
        return None
    return {"screen": direct.tolist(), "floor": np.linalg.inv(direct).tolist()}


class Dashboard:
    world_type = World

    def make_renderer(self, world):
        return mj.Renderer(world.m, height=720, width=1152, max_geom=2500)

    def store_image(self, rgb):
        self.png = encoded(".png", rgb, cv2.IMWRITE_PNG_COMPRESSION, 1)

    def __init__(self, start=Start()):
        self.world = self.renderer = None
        self.playing = False
        self.rate = 1.0
        self.show_forces = False
        self.show_box = True
        self.render_options = None
        self.version = 0
        self.select("follow")
        self.reset(start)

    def close(self):
        if self.renderer is not None:
            close_renderer(self.renderer)
        if self.world is not None:
            self.world.close()
        self.renderer = self.world = None

    def inspect_exposure(self, world, kind):
        # Observer-only ground truth for the pause-and-measure tool.
        d, cam = world.d, world.cam
        self.near = blind_distance(d, cam)
        self.depression = float(np.degrees(np.arcsin(np.clip(d.cam_xmat[cam, 8], -1, 1))))
        self.frustum = footprint(d, cam) if kind == "curve" else None

    def reset(self, spec):
        # Build completely before switching. A failed reset retains the old run.
        seed = {"none": None, "first": 2025, "second": 3116}[spec.perturbation]
        sign = 0
        if spec.seek and seed:
            sign = (1 if spec.start == 2 else -1) * (1 if seed == 2025 else -1)
        w = self.world_type(
            spec.problem,
            spec.start,
            spec.single,
            spec.seek,
            spec.manual,
            layout=spec.layout,
            noise_seed=seed,
            spawn_error=(0.045 * sign, -0.06 * sign),
        )
        try:
            renderer = self.make_renderer(w)
        except Exception:
            w.close()
            raise
        self.close()
        self.spec, self.world, self.renderer = spec, w, renderer
        self.frustum = self.near = self.depression = None
        w.inspect_exposure = self.inspect_exposure
        if renderer is not None:
            self.render_options = mj.MjvOption()
            self.cargo_geoms = np.flatnonzero(
                (w.m.geom_bodyid == w.bin_id) & (w.m.geom_contype == 0)
            )
        self.png_tick = None
        self.version += 1

    def select(self, name):
        if name not in PRESETS:
            raise ValueError("未知机位")
        self.view = name
        self.camera = mj.MjvCamera()
        self.azimuth, self.camera.elevation, self.camera.distance = PRESETS[name]

    def orbit(self, msg):
        dx, dy, scale = (float(msg.get(k, 0)) for k in ("dx", "dy", "zoom"))
        if not all(isfinite(x) and abs(x) <= 720 for x in (dx, dy, scale)):
            return
        c = self.camera
        self.azimuth = (self.azimuth + dx) % 360
        c.elevation = min(-3.0, max(-89.99, c.elevation + dy))
        c.distance = min(26.0, max(0.54, c.distance * (1.0 + min(0.5, max(-0.35, scale)))))

    def command(self, msg):
        if not isinstance(msg, dict):
            raise ValueError("无效的操作")
        action = msg["type"]
        s = self.world.session
        if action in ("start", "reset"):
            self.playing = False
            self.reset(Start.parse(msg["options"]) if action == "start" else self.spec)
            self.playing = bool(msg.get("play", action == "start"))
        elif action == "camera":
            self.select(msg["view"])
        elif action == "forces":
            self.show_forces = not self.show_forces
        elif action == "box":
            self.show_box = not self.show_box
        elif action == "orbit":
            self.orbit(msg)
        elif action == "speed" and msg["rate"] in (0.25, 0.5, 1, 2, 4):
            self.rate = msg["rate"]
        elif action == "pause":
            self.playing = False
        elif action == "step":
            self.playing = False
            self.world.advance()
        elif action == "confirm":
            if s.waiting and not s.finished:
                self.world.advance(True)
                self.playing = True
        elif action == "play":
            if s.paused_at_boundary:
                s.paused_at_boundary = False
                s.single = False
            if s.control.done:
                self.reset(self.spec)
            self.playing = True
        else:
            raise ValueError("未知操作")

    def advance(self, steps):
        for _ in range(steps):
            if not self.playing:
                break
            self.world.advance()
            s = self.world.session
            if s.finished or s.waiting:
                self.playing = False

    def render(self):
        w, c = self.world, self.camera
        root = w.d.qpos
        yaw = yaw_of(w.d)
        c.azimuth = self.azimuth
        if self.view == "plan":
            c.lookat[:] = (0, 0, 0)
        else:
            c.lookat[:] = root[:3]
            if self.view != "above":
                c.azimuth += degrees(yaw)
                c.lookat[2] -= 0.011
                lead = 0.39 if self.view == "behind" else 0.035
                c.lookat[:2] += np.array([cos(yaw), sin(yaw)]) * lead
            else:
                c.lookat[2] = 0.0
                c.lookat[:2] += np.array([cos(yaw), sin(yaw)]) * 0.27
        opt = self.render_options
        opt.flags[mj.mjtVisFlag.mjVIS_CONTACTFORCE] = self.show_forces
        opt.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = self.show_forces
        # Only the observer hides the shell. Retain payload inertia, contacts,
        # and an unmodified RGB stream throughout.
        ids = self.cargo_geoms
        alpha = w.m.geom_rgba[ids, 3]
        try:
            if not self.show_box:
                w.m.geom_rgba[ids, 3] = 0
            self.renderer.update_scene(w.d, camera=c, scene_option=opt)
        finally:
            w.m.geom_rgba[ids, 3] = alpha
        if self.view in ("above", "plan"):
            # Prevent overhead overexposure in the inspection view only.
            scene = self.renderer.scene
            for light in scene.lights[: scene.nlight]:
                light.diffuse[:] *= 0.46 if light.headlight else 0.71
                light.specular[:] *= 0.4
        return cv2.cvtColor(self.renderer.render(), cv2.COLOR_RGB2BGR)

    def plan_markers(self):
        if self.view != "plan" or self.renderer is None:
            return None
        x, y, z = self.world.d.qpos[:3]
        direction = yaw_of(self.world.d)
        p = self.spec.problem
        pts = np.array(
            [
                [x, y, z],
                [x + 0.70 * cos(direction), y + 0.70 * sin(direction), z],
                [7.8, 2.08, 0.1],
                [-8.1, 2.08, 0.1],
                [4.2, 2.08, 0.1],
                [-1, 2.08, 0.1],
                [-1, -2.05, 0.1],
                [-3 - p.lamp, 2.08, 0.1],
                [-3 - p.rail, -2.05, 0.1],
                [6.65, -2.05, 0.1],
            ]
        )
        return overlay_pixels(self.renderer, pts)

    def snapshot(self):
        w = self.world
        s, d = w.session, w.d
        state = s.state()
        lane = w.eyes.lanes() if state["kind"] == "curve" else None
        # A moving step exposes at 5 or 10 Hz. Retain exactly the frame the
        # controller last consumed, including the fourth tick at 5 Hz.
        captured = w.eyes.key is s.control.step
        if captured:
            tick = w.eyes.image_id
            rgb = w.eyes.image
        else:
            tick = s.ticks
            rgb = None
        key = (tick, lane is not None)
        if self.png_tick != key:
            if rgb is None:
                rgb = w.render_sensor()
            self.store_image(rgb)
            self.png_tick = key
        if lane:
            state["line_offset"] = lane["offset"]
            # There is no known length or percentage until the exit is seen.
            state["progress"] = 0.93 if lane["exit"] else None
        elif s.phase == self.spec.start and self.spec.seek and not s.finished:
            state["progress"] = 0.985 if state["kind"] != "curve" else 0.0
        # Sensor retains the exact RGB exposure, independent of observer orbit,
        # decoding delay and the control steps since the last image.
        mapping = None
        if (
            self.renderer is not None
            and self.view == "above"
            and not self.playing
            and lane
            and self.frustum is not None
        ):
            origin = self.frustum[0]
            top_view = ground_map(self.renderer, origin)
            front_view = ground_map(w.sensor, origin)
            if top_view and front_view:
                mapping = {"scene": top_view, "rgb": front_view}
        r = d.xmat[1].reshape((3, 3))
        top = d.geom_xpos[w.m.geom("tray_envelope").id, 2]
        extent = np.dot(np.abs(r[2]), w.m.geom("tray_envelope").size)
        # This join is for the external observer only. The motor policy has
        # already run before the UI receives either position or its error.
        estimated = w.robot.walk.location(s.now)
        sources = []
        if w.eyes.key is s.control.step and state["kind"] != "curve":
            sources = list(w.eyes.survey.last)
        if state["kind"] == "light":
            front_x = float(np.mean(d.site_xpos[w.robot.walk.toes[:2], 0]))
            gap = (front_x + 3 + s.problem.lamp) * sin(s.control.step.heading)
            state["gap"] = gap if gap >= 0 else None
        state.update(
            x=float(d.qpos[0]),
            z=-float(d.qpos[1]),
            yaw=float(yaw_of(d)),
            estimate=[float(estimated.x), float(estimated.y), float(estimated.yaw)],
            positionError=hypot(estimated.x - d.qpos[0], estimated.y - d.qpos[1]),
            landmarks=sources,
            options=asdict(self.spec),
            stages=s.stages,
            playing=self.playing,
            view=self.view,
            rate=self.rate,
            version=self.version,
            mj=mj.__version__,
            lane=lane,
            forces=self.show_forces,
            showBox=self.show_box,
            plan=self.plan_markers(),
            tickRGB=tick,
            cameraHz=round(1 / (DT * EXPOSURE_TICKS[state["kind"]])) if captured else None,
            floorMap=mapping,
            simSteps=round(w.stepcount * DT / w.m.opt.timestep),
            tilt=degrees(atan2(-r[2, 0], hypot(r[2, 1], r[2, 2]))),
            roll=degrees(atan2(r[2, 1], r[2, 2])),
            cameraHeight=float(d.cam_xpos[w.cam, 2]),
            lensDown=self.depression
            if captured
            else degrees(np.arcsin(np.clip(d.cam_xmat[w.cam, 8], -1, 1))),
            frustum=overlay_pixels(self.renderer, self.frustum)
            if lane is not None and self.renderer is not None
            else None,
            lamp=w.eyes.range_pixel if captured else None,
            measuredGap=w.eyes.range_gap if captured else None,
            blindDistance=self.near if captured else blind_distance(d, w.cam),
            feet=foot_loads(w.m, w.d),
            distance=w.odometer,
            velocity=w.robot.speed,
            zBody=float(d.qpos[2]),
            clearance=float(0.40 - top - extent),
            weight=w.robot.walk.mass,
            torque=float(np.max(np.abs(d.ctrl))),
            impact=sorted(w.contacts),
        )
        return state

    def packet(self):
        outside = encoded(".jpg", self.render(), cv2.IMWRITE_JPEG_QUALITY, 90)
        state = json.dumps(
            self.snapshot(), ensure_ascii=False, allow_nan=False, separators=(",", ":")
        ).encode()
        # Length-delimited JSON, observer JPEG, then unmodified lossless camera PNG.
        return struct.pack("<II", len(state), len(outside)) + state + outside + self.png
