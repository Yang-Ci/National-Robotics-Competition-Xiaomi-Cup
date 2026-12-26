"""CyberDog LCM boundary. Nothing is sent until the first accepted command."""

from dataclasses import replace
from math import hypot, isfinite, pi
from threading import Event, Lock, Thread
from time import monotonic

from .model import Pose, Sample
from .motion import wrap
from .platform_sensors import BodyStream
from .wire import localization_lcmt, robot_control_cmd_lcmt, robot_control_response_lcmt


def encode(config, cmd, count):
    msg = robot_control_cmd_lcmt()
    msg.life_count = count % 128
    if cmd.posture:
        msg.mode, msg.gait_id = {"stand": config.stand, "lie": config.lie}[cmd.posture]
    else:
        p = config.profiles[cmd.profile]
        if not (
            abs(cmd.forward) <= p.speed and abs(cmd.yaw) <= p.yaw_rate and abs(cmd.lateral) <= 0.08
        ):
            raise ValueError("velocity outside profile")
        msg.mode, msg.gait_id = 11, p.gait if cmd.forward or cmd.yaw or cmd.lateral else 1
        msg.vel_des = [cmd.forward, cmd.lateral, cmd.yaw]
        msg.pos_des = [0.0, 0.0, p.height if cmd.height is None else cmd.height]
        msg.rpy_des = [0.0, p.pitch if cmd.pitch is None else cmd.pitch, 0.0]
        msg.step_height = [p.lift if cmd.lift is None else cmd.lift] * 2
        if not (
            0.12 <= msg.pos_des[2] <= 0.35
            and abs(msg.rpy_des[1]) <= 0.35
            and 0.01 <= msg.step_height[0] <= 0.15
        ):
            raise ValueError("invalid body command")
    return msg.encode()


def feedback(config, msg):
    if (
        msg.switch_status not in (0, 1)
        or msg.ori_error
        or msg.footpos_error
        or any(msg.motor_error)
    ):
        return (
            "",
            f"运控故障 switch={msg.switch_status} ori={msg.ori_error} foot={msg.footpos_error} motors={msg.motor_error}",
        )
    if msg.switch_status == 0 and msg.order_process_bar == 100:
        pair = msg.mode, msg.gait_id
        if pair == config.stand:
            return "stand", ""
        if pair == config.lie:
            return "lie", ""
    return "", ""


class Robot:
    def __init__(self, config, factory=None):
        config.require_hardware()
        if factory is None:
            from lcm import LCM

            factory = LCM
        self.config = config
        self.lock = Lock()
        self.closed = Event()
        self.sample = Sample(Pose(0, 0, 0), -1.0, -1.0)
        self.last_stamp = None
        self.body_stream = BodyStream()
        self.counter = 0
        self.last = None
        self.fault = ""
        self.threads = []

        def bus(port):
            return factory(f"udpm://239.255.76.67:{port}?ttl=255")

        self.tx = bus(7671)
        for port, channel, callback in (
            (7667, "global_to_robot", self._location),
            (7670, "robot_control_response", self._response),
        ):
            rx = bus(port)
            rx.subscribe(channel, callback).set_queue_capacity(1)
            self.threads.append(Thread(target=self._receive, args=(rx,), daemon=True))
        self.threads.append(Thread(target=self._watchdog, daemon=True))
        for thread in self.threads:
            thread.start()

    def _receive(self, rx):
        try:
            while not self.closed.is_set():
                rx.handle_timeout(50)
        except Exception as exc:
            with self.lock:
                self.fault = f"LCM 接收失败 {exc}"

    def _location(self, _, data):
        msg = localization_lcmt.decode(data)
        with self.lock:
            if self.last_stamp is not None and msg.timestamp <= self.last_stamp:
                return
            self.last_stamp = msg.timestamp
            self.body_stream.add(monotonic(), msg.rpy[0], msg.rpy[1], msg.omegaBody, msg.vBody)
            if not all(map(isfinite, (*msg.rpy, *msg.xyz, *msg.vxyz))):
                self.fault = "无效姿态"
                return
            yaw = msg.rpy[2] + (pi if abs(msg.rpy[0]) >= pi / 2 else 0.0)
            p = Pose(msg.xyz[0], msg.xyz[1], wrap(yaw))
            self.sample = replace(
                self.sample, pose=p, pose_time=monotonic(), speed=hypot(*msg.vxyz[:2])
            )

    def _response(self, _, data):
        msg = robot_control_response_lcmt.decode(data)
        state, error = feedback(self.config, msg)
        with self.lock:
            self.fault = self.fault or error
            self.sample = replace(
                self.sample,
                posture=state,
                status_time=monotonic(),
                walking=msg.mode == 11 and not msg.switch_status,
            )

    def body_motion(self, image_stamp):
        with self.lock:
            return self.body_stream.pair(image_stamp)

    def snapshot(self):
        with self.lock:
            return replace(self.sample, fault=self.fault)

    def _publish(self, cmd):
        self.counter = (self.counter + 1) % 128
        self.tx.publish("robot_control_cmd", encode(self.config, cmd, self.counter))

    def send(self, cmd):
        with self.lock:
            if self.fault or self.closed.is_set():
                self._stop()
                raise RuntimeError(self.fault or "robot closed")
            self._publish(cmd)
            self.last = cmd
            self.deadline = monotonic() + 0.20

    def _stop(self):
        if self.last is not None and not self.last.posture:
            zero = replace(self.last, forward=0.0, yaw=0.0, lateral=0.0)
            for _ in range(3):
                self._publish(zero)
        self.last = None

    def stop(self):
        with self.lock:
            self._stop()

    def _watchdog(self):
        while not self.closed.wait(0.025):
            with self.lock:
                if self.last is not None and (self.fault or monotonic() > self.deadline):
                    self.fault = self.fault or "运控指令中断"
                    self._stop()

    def close(self):
        self.closed.set()
        try:
            self.stop()
        finally:
            for thread in self.threads:
                thread.join(timeout=0.5)
