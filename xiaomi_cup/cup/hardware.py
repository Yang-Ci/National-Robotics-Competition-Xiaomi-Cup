"""Real ROS sensor subscriptions and speech, isolated from the simulation."""

from dataclasses import replace
from shutil import which
from subprocess import Popen, TimeoutExpired
from time import monotonic

import numpy as np

from .camera import Camera
from .depth import front_range, metres
from .interaction import Inputs, local_inputs
from .model import Vision
from .onboard import Navigator
from .platform_sensors import LaneSource
from .preview_control import Limits
from .rig import load_optics
from .transport import Robot


class Sensors:
    def __init__(self, node, config, ocr, tap_code):
        from cv_bridge import CvBridge
        from protocol.msg import BmsStatus, TouchStatus
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CompressedImage, Image

        self.bridge = CvBridge()
        self.clock = node.get_clock()
        self.camera = Camera(config.camera, ocr)
        self.inputs = Inputs()
        self.error = ""
        self.front = (-1.0, None)
        self.tap_code = tap_code
        self.rgb_time = self.depth_time = -1.0
        self.rgb_shape = self.depth_shape = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for kind, name, callback in (
            (CompressedImage, "/image_rgb/compressed", self._rgb),
            (Image, "/camera/aligned_depth_to_color/image_raw", self._depth),
            (BmsStatus, "bms_status", self._power),
            (TouchStatus, "touch_status", self._touch),
        ):
            node.create_subscription(
                kind, name, callback, qos, callback_group=MutuallyExclusiveCallbackGroup()
            )

    def stamp(self, msg, max_age=0.30):
        stamp = msg.header.stamp
        age = (self.clock.now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1e-9
        return monotonic() - age if 0 <= age < max_age else None

    def _power(self, msg):
        stamp = self.stamp(msg, 1.5)
        if stamp is not None:
            connected = (
                msg.power_wired_charging or msg.power_expower_supply or msg.power_finished_charging
            )
            self.inputs.update_power(connected, stamp)

    def _touch(self, msg):
        stamp = self.stamp(msg)
        if stamp is not None and msg.touch_state == self.tap_code:
            self.inputs.touch(stamp)

    def _rgb(self, msg):
        stamp = self.stamp(msg)
        if stamp is None:
            return
        try:

            def decode():
                frame = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
                self.rgb_shape = frame.shape[:2]
                return frame

            if self.rgb_shape is None:
                decode()
            self.camera.update_image(stamp, decode)
            self.rgb_time = stamp
        except Exception as exc:
            self.error = f"RGB 处理失败 {exc}"

    def _depth(self, msg):
        stamp = self.stamp(msg)
        if stamp is None:
            return
        try:
            z = metres(self.bridge.imgmsg_to_cv2(msg, "passthrough"), msg.encoding)
            self.camera.update_depth(stamp, z)
            self.front = (stamp, front_range(z))
            if np.isfinite(z).mean() > 0.1:
                self.depth_shape = z.shape
                self.depth_time = stamp
        except Exception as exc:
            self.error = f"深度转换失败 {exc}"

    def ready(self, now):
        return (
            self.front[1] is not None
            and self.rgb_shape is not None
            and self.rgb_shape == self.depth_shape
            and now - self.rgb_time < 0.30
            and now - self.depth_time < 0.30
            and abs(self.rgb_time - self.depth_time) < 0.08
        )


class Hardware:
    def __init__(self, node, config, ocr, tap_code, lane_camera=""):
        config.require_hardware()
        if not which("espeak-ng"):
            raise RuntimeError("请先安装 espeak-ng")
        if ocr:
            import pytesseract

            pytesseract.get_tesseract_version()
        self.source = LaneSource(load_optics(lane_camera))
        p = config.profiles["curve"]
        self.limits = Limits(
            min(0.23, p.speed),
            min(1.1, p.yaw_rate),
            config.motion.acceleration,
            config.motion.angular_acceleration,
        )
        self.sensors = Sensors(node, config, ocr, tap_code)
        self.robot = Robot(config)
        self.voice = None

    def navigator(self):
        return Navigator(self.source.optics, self.limits)

    def _read(self):
        sample = self.robot.snapshot()
        if sample.fault or self.sensors.error:
            raise RuntimeError(sample.fault or self.sensors.error)
        return sample

    def preflight(self):
        sample = self._read()
        power, _ = self.sensors.inputs.snapshot()
        now = monotonic()
        ready = (
            self.sensors.ready(now)
            and sample.pose.valid()
            and now - sample.pose_time < 0.30
            and now - sample.status_time < 0.30
        )
        return now, power, ready

    def sample(self, machine):
        sample = self._read()
        if machine.step.kind == "curve":
            pair = self.sensors.camera.select(machine.step, onboard=True)
            reading = self.source.sample(self.robot.body_motion, pair)
            vision = Vision(onboard=reading)
        else:
            vision = self.sensors.camera.select(machine.step, machine.probe)
        confirmed, charging = local_inputs(
            self.sensors.inputs, machine.step, machine.entered, monotonic()
        )
        if self.voice is not None:
            code = self.voice.poll()
            if code is not None:
                self.voice = None
                if code:
                    raise RuntimeError("语音播报失败")
        stamp, distance = self.sensors.front
        return replace(
            sample,
            clearance=distance if monotonic() - stamp < 0.30 else None,
            vision=vision,
            confirmed=confirmed,
            charging=charging,
            speaking=self.voice is not None,
        )

    def send(self, cmd):
        self.robot.send(cmd)
        if cmd.speech:
            self.voice = Popen(["espeak-ng", "-v", "cmn", cmd.speech])

    def stop(self):
        self.robot.stop()

    def finish(self):
        try:
            self.robot.stop()
        finally:
            if self.voice is not None and self.voice.poll() is None:
                self.voice.terminate()
                try:
                    self.voice.wait(timeout=1.0)
                except TimeoutExpired:
                    self.voice.kill()
                    self.voice.wait()
            self.voice = None

    def close(self):
        self.robot.close()
