"""In-process MuJoCo world. Only simulated joints are actuated. No ROS/LCM imports."""

from base64 import b64encode
from dataclasses import replace
from math import cos, hypot, pi, sin

import cv2
import front
import numpy as np
from simulator import CONFIG, DT, FRONT_FOOT, ORIGIN, Session

from cup.model import Command, Pose, Sample, Vision
from cup.motion import wrap
from cup.onboard import Navigator, Reading
from cup.rig import Optics
from cup.vision import observe

from .drive import Walk, yaw_of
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


# Shoulder heights and body attitudes for the stationary marker scans.
# Targets affect the leg IK only. All camera poses follow the moving body.
GAZE = {
    "A": (-0.145, 0.237),
    "B": (-0.444, 0.217),
    "arrow": (-0.278, 0.23),
    "light": (-0.38, 0.215),
}


class Dynamics:
    def __init__(self, m, d, position, down=False):
        self.walk = Walk(
            m, d, *world_pose(position), height=0.126 if down else 0.24, ground=surface
        )
        self.m, self.d = m, d
        self.posture = "lie" if down else "stand"
        self.speed = 0.0
        self.gaze = None
        self.fault = ""
        self.contacts = set()
        self.max_tilt = 0.0
        self.last = Command()
        self.range_groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self.range_hit = np.empty(1, dtype=np.int32)
        self.settle()

    def settle(self):
        for _ in range(6):
            self.advance(Command(height=self.walk.height, posture=self.posture), DT)

    @property
    def pose(self):
        return Pose(
            CONFIG.track["exit"] + self.d.qpos[1],
            ORIGIN - self.d.qpos[0],
            wrap(yaw_of(self.d) - pi / 2),
        )

    def clearance(self):
        """Horizontal terrain rays from the shoulders. These are simulated ranges."""
        x, y, z = self.d.qpos[:3]
        a = yaw_of(self.d)
        c, s = cos(a), sin(a)
        direction = np.array([c, s, 0.0])
        nearest = float("inf")
        for side in (-0.11, 0.0, 0.11):
            start = np.array([x - s * side, y + c * side, z + 0.015])
            r = mj.mj_ray(
                self.m, self.d, start, direction, self.range_groups, 1, -1, self.range_hit
            )
            if r >= 0:
                nearest = min(nearest, r)
        return nearest

    def sample(self, now, control, confirm=True):
        self.gaze = None
        self.walk.sensor_mode(control.step.kind == "curve")
        if self.walk.feedback:
            leg = self.walk.feedback.legs
            return Sample(
                Pose(leg.x, leg.y, leg.yaw),
                now,
                now,
                self.posture,
                speed=hypot(leg.vx, leg.vy),
                clearance=None,
            )
        if control.step.kind == "scan":
            self.gaze = GAZE[control.step.name]
        elif control.step.kind == "light" and not control.light.complete:
            # Let the rear axle leave the downhill transition before extending
            # the front legs for the upward inspection. Use the surveyed grade,
            # independent of the lamp position and of the chosen problem.
            x, y = self.d.qpos[:2]
            heading = yaw_of(self.d)
            rear = surface(x - FRONT_FOOT * cos(heading), y - FRONT_FOOT * sin(heading))
            if rear < 0.014:
                self.gaze = GAZE["light"]
        return Sample(
            self.pose,
            now,
            now,
            self.posture,
            vision=Vision(),
            confirmed=confirm,
            charging=control.step.kind == "charge" and confirm,
            speed=self.speed,
            fault=self.fault,
            clearance=self.clearance(),
        )

    def advance(self, cmd, dt):
        if self.gaze is not None:
            pitch, height = self.gaze
            cmd = replace(cmd, pitch=pitch, height=height, lift=0.022)
        self.walk.advance(cmd, dt)
        self.last = cmd
        d = self.d
        if self.walk.feedback:
            leg = self.walk.feedback.legs
            normal = cos(leg.roll) * cos(leg.pitch)
            self.speed = hypot(leg.vx, leg.vy)
        else:
            normal = d.xmat[1, 8]
            self.speed = hypot(*d.qvel[:2])
        self.max_tilt = max(self.max_tilt, float(np.arccos(np.clip(normal, -1, 1))))
        if normal < 0.67:
            self.fault = "机身失稳"
        self.posture = (
            "lie"
            if cmd.posture == "lie" and self.walk.height < 0.132
            else ("stand" if cmd.posture == "stand" and self.walk.height > 0.205 else "")
        )
        for pair in d.contact.geom:
            for geom in pair:
                name = self.m.geom(geom).name
                if name in (
                    "height_bar",
                    "gate_post0",
                    "gate_post1",
                    "yellow_light",
                    "tray_envelope",
                    "head",
                    "neck",
                    "torso",
                ):
                    self.contacts.add(name)
                    self.fault = "碰撞 · " + name


class Camera:
    def __init__(self, world, previous):
        self.world = world
        self.labels = previous.labels
        self.image_id = -100
        self.last = None
        self.key = None
        self.image = None
        self.depth = None
        self.range_pixel = None
        self.range_gap = None
        self.inspect_exposure = None
        self.pilots = []
        self.samples = 0

    def project_lamp(self, u, v, r, depth):
        """Convert front surface depth to distance along the ground to the sphere centre."""
        env = self.world
        d, cam = env.d, env.cam
        ray = d.cam_xmat[cam].reshape(3, 3) @ np.array(
            [(u - front.CX) / front.FX, -(v - front.CY) / front.FY, -1.0]
        )
        # Optical depth is a z distance. Move another 10 cm along the unit ray
        # from the near skin of the ball to its centre.
        centre = d.cam_xpos[cam] + ray * (depth + 0.10 / np.linalg.norm(ray))
        yaw = yaw_of(d)
        gap = (centre - d.qpos[:3]) @ (cos(yaw), sin(yaw), 0.0) - FRONT_FOOT
        self.range_pixel = [float(u), float(v), float(r)]
        self.range_gap = float(gap)
        # LampStop expects a range referenced to its configured front offset.
        return float(gap + CONFIG.front_offset)

    def capture(self, session, sample):
        step = session.control.step
        if step.kind not in ("curve", "scan", "light"):
            self.key = None
            return sample.vision
        if step.kind == "curve":
            travel = self.world.robot.walk.feedback.legs.reading(session.now)
        if self.key is step and session.ticks - self.image_id < 2:
            if step.kind == "curve":
                return Vision(self.last.stamp, onboard=Reading(travel))
            return self.last
        self.key = step
        env = self.world
        self.image = env.render_sensor()
        if self.inspect_exposure:
            self.inspect_exposure(env, step.kind)
        self.image_id = session.ticks
        self.depth = None
        self.range_pixel = None
        self.range_gap = None
        if step.kind == "curve":
            self.depth = env.render_depth()
            if env.noise:
                self.image = env.noise.color(self.image)
                self.depth = env.noise.depth(self.depth)
            self.last = Vision(session.now, onboard=Reading(travel, self.image, self.depth))
            self.samples += 1
        elif step.kind == "scan":
            self.last = observe(step.name, self.image, session.now, CONFIG.camera)
            if self.last.label:
                self.labels[step.name] = self.last.label
        else:
            self.depth = env.render_depth()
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
        pilot = Navigator(Optics(**front.description()))
        self.pilots.append(pilot)
        return pilot

    @property
    def sightings(self):
        return [sum(p.sightings[i] for p in self.pilots) for i in range(3)]

    def lanes(self):
        pilot = self.world.session.control.navigator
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
        position = stages.robot.pose
        lateral, angle = spawn_error
        if lateral or angle:
            if not seek or abs(lateral) > 0.12 or abs(angle) > 0.25:
                raise ValueError("初始偏差仅适用于黄线入口")
            position = Pose(
                position.x - sin(position.yaw) * lateral,
                position.y + cos(position.yaw) * lateral,
                position.yaw + angle,
            )
        self.robot = Dynamics(self.m, self.d, position, stages.down > 0.5)
        self.noise = Noise(noise_seed) if noise_seed is not None else None
        self.robot.walk.noise = self.noise
        self.eyes = Camera(self, stages.sensors)
        stages.robot = self.robot
        stages.sensors = self.eyes
        stages.control.navigator_factory = self.eyes.navigator
        self.stepcount = 0
        self.odometer = 0.0
        self.bin_id = self.m.body("cargo").id
        # The compiled model already carries the initial payload.

    def load(self, filled):
        # Rigid, centred load equivalent to 15 table tennis balls at 2.7 g.
        if self.payload >= 0:
            self.m.geom_rgba[self.payload, 3] = float(filled)
        mass, com, inertia = cargo_inertia(filled)
        self.m.body_mass[self.bin_id] = mass
        self.m.body_ipos[self.bin_id, 2] = com
        self.m.body_inertia[self.bin_id] = inertia
        # Recompute constants on scratch data so no running state is reset.
        # mj_setConst also derives statistics from the *whole hall*. Keep the
        # authored viewing scale, otherwise 2 cm of near clipping becomes 86 cm.
        extent = self.m.stat.extent
        center = self.m.stat.center.copy()
        mj.mj_setConst(self.m, mj.MjData(self.m))
        self.m.stat.extent = extent
        self.m.stat.center[:] = center
        w = self.robot.walk
        w.mass = mj.mj_getTotalmass(self.m)
        w.weight = w.mass * 9.81
        mj.mj_forward(self.m, self.d)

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
        # Contact telemetry belongs to the referee, never to the estimator.
        if self.robot.walk.feedback and self.robot.fault:
            s.control.abort(self.robot.fault)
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
