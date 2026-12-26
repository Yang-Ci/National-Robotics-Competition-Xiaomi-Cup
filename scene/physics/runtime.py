"""In-process MuJoCo world. Only simulated joints are actuated. No ROS/LCM imports."""

from base64 import b64encode
from dataclasses import replace
from math import cos, hypot, pi, sin

import cv2
import front
import numpy as np
from simulator import CONFIG, DT, FRONT_FOOT, ORIGIN, Session

from cup.ground_vision import clearance
from cup.inertial import attitude
from cup.model import Command, Pose, Sample, Vision
from cup.motion import wrap
from cup.onboard import Navigator, Reading
from cup.rig import Optics
from cup.survey import Survey
from cup.vision import observe

from .drive import Walk
from .engine import mj
from .field import DEFAULT, compile_field, surface
from .paint import board, png
from .perturb import Noise
from .robot import cargo_inertia


def signs(p):
    return {
        key: b64encode(png(board(label))).decode("ascii")
        for key, label in [("A", "A-" + str(p.a)), ("B", "B-" + str(p.b)), ("arrow", p.arrow)]
    }


def world_pose(p):
    return ORIGIN - p.y, p.x - CONFIG.track["exit"], p.yaw + pi / 2


def practice_checkpoint(phase):
    """Reset fixture after an earlier chapter, before physics begins."""
    if phase == 2:
        return Pose(CONFIG.track["exit"] - 0.17, ORIGIN - 2.0, pi / 2)
    if phase == 11:
        return Pose(CONFIG.track["exit"], ORIGIN - 6.5, pi)
    raise ValueError("未知巡线阶段")


def footprint(d, camera_id):
    """Bottom edge and the first 1.6 m of the rectified camera on z=0."""
    pos = d.cam_xpos[camera_id]
    mat = d.cam_xmat[camera_id].reshape(3, 3)
    origin = pos.copy()
    origin[2] = 0
    edge = []
    for u in (0, front.WIDTH / 2, front.WIDTH - 1):
        ray = mat @ ((u - front.CX) / front.FX, -(front.HEIGHT - 1 - front.CY) / front.FY, -1.0)
        if ray[2] >= -1e-5:
            return None
        edge.append(pos - ray * (pos[2] / ray[2]))
    far = []
    for u in (0, front.WIDTH - 1):
        bottom = (u - front.CX) / front.FX
        z = (-pos[2] / 1.60 - mat[2, 0] * bottom + mat[2, 2]) / mat[2, 1]
        far.append(pos + mat @ (bottom, z, -1.0) * 1.60)
    return np.array([origin, *edge, *far])


def blind_distance(d, camera_id):
    """Forward distance in metres from camera to bottom-centre pixel on level ground."""
    cam = d.cam_xpos[camera_id]
    q = d.cam_xmat[camera_id].reshape(3, 3)
    ray = q @ (
        (front.WIDTH / 2 - front.CX) / front.FX,
        -(front.HEIGHT - 1 - front.CY) / front.FY,
        -1.0,
    )
    if ray[2] >= -1e-5:
        return None
    return float(-cam[2] / ray[2] * hypot(ray[0], ray[1]))


OPTICS = Optics(**front.description())
# Exposure periods in 50 ms control ticks. Stationary operator actions do
# not require an image. A spectator can still request the current view.
EXPOSURE_TICKS = {"curve": 2, "scan": 2, "light": 2, "walk": 4, "dock": 4, "turn": 4}


# Shoulder heights and body attitudes for the stationary marker scans.
# Targets affect the leg IK only. All camera poses follow the moving body.
GAZE = {
    "A": (-0.145, 0.237),
    "B": (-0.444, 0.217),
    "arrow": (-0.278, 0.23),
    "light": (-0.38, 0.215),
}


class Dynamics:
    SETTLE_TICKS = 6

    def __init__(self, m, d, position, down=False, *, noise=None, spawn_error=(0.0, 0.0)):
        self.walk = Walk(
            m,
            d,
            *world_pose(position),
            height=0.126 if down else 0.24,
            ground=surface,
            noise=noise,
            spawn_error=spawn_error,
        )
        self.posture = "lie" if down else "stand"
        self.speed = 0.0
        self.gaze = None
        self.looking_up = False
        self.fault = ""
        self.max_tilt = 0.0
        self.last = Command()
        self.settle()

    def settle(self):
        for _ in range(self.SETTLE_TICKS):
            self.advance(Command(height=self.walk.height, posture=self.posture), DT)

    @property
    def pose(self):
        leg = self.walk.location(self.walk.feedback.stamp)
        return Pose(
            CONFIG.track["exit"] + leg.y,
            ORIGIN - leg.x,
            wrap(leg.yaw - pi / 2),
        )

    def clearance(self, depth):
        return clearance(depth, OPTICS)

    def sample(self, now, control, confirm=True):
        self.gaze = None
        leveling = False
        curve = control.step.kind == "curve"
        self.walk.sensor_mode(curve)
        if curve:
            t = self.walk.travel(now)
            return Sample(
                Pose(t.x, t.y, t.yaw),
                now,
                now,
                self.posture,
                fault=self.fault,
                speed=self.speed,
                clearance=None,
            )
        if control.step.kind == "scan":
            self.gaze = GAZE[control.step.name]
        elif control.step.kind == "light" and not control.light.complete:
            # Leave the grade before looking up. Use the surveyed slope and
            # the proprioceptive estimate, never the problem's lamp position.
            leg = self.walk.location(now)
            tail = FRONT_FOOT + 0.066
            rear = surface(leg.x - tail * cos(leg.yaw), leg.y - tail * sin(leg.yaw))
            if rear < 0.001 and leg.pitch < 0.055:
                self.gaze = GAZE["light"]
                self.looking_up = True
        elif control.step.kind == "light" and self.looking_up:
            # Keep all four feet planted during the pitch transition. Release
            # once per scan, so a later grade cannot re-arm this interlock.
            leg = self.walk.feedback.legs
            leveling = (
                abs(leg.pitch) > 0.025
                or abs(leg.roll) > 0.04
                or hypot(*leg.rate[:2]) > 0.14
                or leg.height < 0.228
            )
            self.looking_up = leveling
        return Sample(
            self.pose,
            now,
            now,
            self.posture,
            confirmed=confirm,
            charging=control.step.kind == "charge" and confirm,
            speed=self.speed,
            fault=self.fault,
            clearance=None,
            leveling=leveling,
            # A body-frame range must include the forward camera lever arm
            # plus a 10 cm buffer, before speed-dependent braking distance.
            standing_clearance=front.POSITION[0] + 0.10,
        )

    def advance(self, cmd, dt):
        if self.gaze is not None:
            pitch, height = self.gaze
            cmd = replace(cmd, pitch=pitch, height=height, lift=0.022)
        self.walk.advance(cmd, dt)
        self.last = cmd
        leg = self.walk.feedback.legs
        normal = cos(leg.roll) * cos(leg.pitch)
        self.speed = hypot(leg.vx, leg.vy)
        self.max_tilt = max(self.max_tilt, float(np.arccos(np.clip(normal, -1, 1))))
        if normal < 0.67:
            self.fault = "机身失稳"
        self.posture = (
            "lie"
            if cmd.posture == "lie" and leg.height < 0.145
            else ("stand" if cmd.posture == "stand" and leg.height > 0.205 else "")
        )


class Camera:
    def __init__(self, robot, read_rgbd, previous):
        self.robot, self.read_rgbd = robot, read_rgbd
        self.labels = previous.labels
        self.image_id = -100
        self.last = None
        self.key = None
        self.image = None
        self.depth = None
        self.range_pixel = None
        self.range_gap = None
        self.pilots = []
        self.samples = 0
        self.survey = Survey(OPTICS)
        self.forward_range = None

    def project_lamp(self, u, v, r, depth):
        """Convert front surface depth to distance along the ground to the sphere centre."""
        leg = self.robot.walk.feedback.legs
        ray = np.array([(u - front.CX) / front.FX, (v - front.CY) / front.FY, 1.0]) @ front.ROTATION
        centre = front.POSITION + ray * (depth + 0.10 / np.linalg.norm(ray))
        gap = attitude(leg.roll, leg.pitch)[0] @ centre - FRONT_FOOT
        self.range_pixel = [float(u), float(v), float(r)]
        self.range_gap = float(gap)
        # LampStop expects a range referenced to its configured front offset.
        return float(gap + CONFIG.front_offset)

    def measure(self, session, sample):
        vision = self.capture(session, sample)
        if session.control.step.kind == "curve":
            return replace(sample, vision=vision)
        return replace(sample, pose=self.robot.pose, vision=vision, clearance=self.forward_range)

    def capture(self, session, sample):
        step = session.control.step
        period = EXPOSURE_TICKS.get(step.kind)
        if period is None:
            self.key = None
            self.forward_range = None
            return sample.vision
        if step.kind == "curve":
            travel = self.robot.walk.travel(session.now)
        if self.key is step and session.ticks - self.image_id < period:
            if step.kind == "curve":
                return Vision(self.last.stamp, onboard=Reading(travel))
            return self.last
        self.key = step
        self.image, self.depth = self.read_rgbd(step.kind)
        self.image_id = session.ticks
        self.range_pixel = None
        self.range_gap = None
        if step.kind == "curve":
            self.last = Vision(session.now, onboard=Reading(travel, self.image, self.depth))
            self.samples += 1
            return self.last

        self.last = Vision(session.now)
        if step.kind == "scan":
            self.last = observe(step.name, self.image, session.now, CONFIG.camera)
            if self.last.label:
                self.labels[step.name] = self.last.label
        self.forward_range = self.robot.clearance(self.depth)
        walk = self.robot.walk
        leg = walk.feedback.legs
        tilt = self.survey.observe(
            walk.travel(session.now),
            walk.alignment,
            self.depth,
            arrow_visible=step.kind == "scan" and self.last.label in ("left", "right"),
        )
        if tilt is not None:
            leg.roll += tilt[0]
            leg.pitch += tilt[1]
        if "north" in self.survey.last or "east" in self.survey.last:
            bias = self.survey.yaw_calibration.observe(
                session.now, walk.alignment.angle, leg.removed_yaw
            )
            if bias is not None:
                leg.visual_bias = bias
        if step.kind == "light":
            model = replace(CONFIG.camera, fx=front.FX / front.WIDTH)
            self.last = observe(
                "light",
                self.image,
                session.now,
                model,
                depth=self.depth,
                project_lamp=self.project_lamp,
            )
        return self.last

    def preview(self):
        # The native dashboard transmits the exact RGB separately from JSON.
        return None

    def navigator(self):
        pilot = Navigator(OPTICS)
        self.pilots.append(pilot)
        return pilot

    @property
    def sightings(self):
        return [sum(p.sightings[i] for p in self.pilots) for i in range(3)]

    def lanes(self):
        pilot = self.pilots[-1] if self.pilots else None
        if pilot is None or pilot.image is None:
            return None
        from .telemetry import lane_view

        return lane_view(pilot)


def close_renderer(renderer):
    # In 3.2.7 closing an inactive GL context may delete the current one's
    # framebuffer. Activate only the owner before releasing its resources.
    context = getattr(renderer, "_gl_context", None)
    if context is not None:
        context.make_current()
    renderer.close()


def set_payload(model, bin_id, walk, filled):
    mass, com, inertia = cargo_inertia(filled)
    model.body_mass[bin_id] = mass
    model.body_ipos[bin_id, 2] = com
    model.body_inertia[bin_id] = inertia
    # Recompute constants on scratch data so no running state is reset.
    # mj_setConst also derives statistics from the *whole hall*. Keep the
    # authored viewing scale, otherwise 2 cm of near clipping becomes 86 cm.
    extent = model.stat.extent
    center = model.stat.center.copy()
    mj.mj_setConst(model, mj.MjData(model))
    model.stat.extent = extent
    model.stat.center[:] = center
    walk.mass = mj.mj_getTotalmass(model)
    walk.weight = walk.mass * 9.81


class World:
    cards = staticmethod(signs)

    def build_plant(self, p, loaded, full, layout):
        self.m = compile_field(p, loaded, full, layout)
        self.d = mj.MjData(self.m)
        self.cam = self.m.camera("front_rgb").id
        self.sensor = mj.Renderer(self.m, front.HEIGHT, front.WIDTH)
        self.payload = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_GEOM, "balls")

    def __init__(
        self,
        p=DEFAULT,
        start=2,
        single=True,
        seek=True,
        manual=False,
        full=True,
        layout="standard",
        noise_seed=None,
        spawn_error=(0.0, 0.0),
    ):
        lateral, angle = spawn_error
        if not (-0.12 <= lateral <= 0.12 and -0.25 <= angle <= 0.25):
            raise ValueError("初始偏差超出范围")
        stages = Session(
            p,
            self.cards(p),
            start=start,
            single=single,
            manual=manual,
            seek_curve=seek,
            warm_lane=practice_checkpoint,
        )
        self.session = stages
        self.build_plant(p, stages.loaded, full, layout)
        # A complete run has just one prior: the nominal dock fixture.
        # A practice launch uses its checkpoint instead. Neither sees spawn_error.
        position = stages.robot.pose if start else Pose(0.0, 0.0, 0.0)
        self.noise = Noise(noise_seed) if noise_seed is not None else None
        self.robot = Dynamics(
            self.m, self.d, position, stages.down > 0.5, noise=self.noise, spawn_error=spawn_error
        )
        self.inspect_exposure = None
        self.eyes = Camera(self.robot, self.read_rgbd, stages.sensors)
        stages.robot = self.robot
        stages.sensors = self.eyes
        stages.control.navigator_factory = self.eyes.navigator
        self.stepcount = 0
        self.odometer = 0.0
        self.contacts = set()
        self.bin_id = self.m.body("cargo").id
        # The compiled model already carries the initial payload.

    def load(self, filled):
        # Rigid, centred load equivalent to 15 table tennis balls at 2.7 g.
        if self.payload >= 0:
            self.m.geom_rgba[self.payload, 3] = float(filled)
        set_payload(self.m, self.bin_id, self.robot.walk, filled)
        mj.mj_forward(self.m, self.d)

    def read_rgbd(self, kind):
        """Acquire one exposure. The consumer gets pixels and optical depth only."""
        bgr = self.render_sensor()
        depth = self.render_depth()
        if self.inspect_exposure:
            self.inspect_exposure(self, kind)
        if self.noise:
            bgr, depth = self.noise.color(bgr), self.noise.depth(depth)
        return bgr, depth

    def render_sensor(self):
        self.sensor.update_scene(self.d, camera="front_rgb")
        return cv2.cvtColor(self.sensor.render(), cv2.COLOR_RGB2BGR)

    def render_depth(self):
        # Keep exactly the same scene, optical frame and timestamp as render_sensor.
        self.sensor.enable_depth_rendering()
        try:
            return self.sensor.render()
        finally:
            self.sensor.disable_depth_rendering()

    def advance(self, confirm=False):
        s = self.session
        if s.finished or (s.waiting and not confirm):
            return
        loaded = s.loaded
        x, y = self.d.qpos[:2]
        s.tick(confirm)
        # Referee-only telemetry. Never fed back to a policy or fault signal.
        for pair in self.d.contact.geom:
            for geom in pair:
                name = self.m.geom(geom).name
                if (
                    name
                    in (
                        "height_bar",
                        "yellow_light",
                        "dock",
                        "tray_envelope",
                        "head",
                        "neck",
                        "chest",
                        "torso",
                    )
                    or name.startswith(("ear", "gate_", "lamp_", "light_"))
                    or name.endswith(("_foot", "_stem", "_sign"))
                ):
                    self.contacts.add(name)
        self.odometer += hypot(self.d.qpos[0] - x, self.d.qpos[1] - y)
        if s.loaded != loaded:
            self.load(s.loaded)
        self.stepcount += 1

    def close(self):
        close_renderer(self.sensor)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
