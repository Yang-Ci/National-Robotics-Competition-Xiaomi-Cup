"""Optional native-only differential check of the entire sensor-to-torque path.

Alongside a live run, drive a second mission from copies of the sampled
signals. The second robot has a kinematic model but no physical state or
renderer. Compare each command and every motor update, not just the result.
"""

from collections import deque
from dataclasses import replace
from unittest.mock import patch

import numpy as np
from simulator import Session

from . import drive
from .engine import MotorPort
from .field import compile_field
from .runtime import Camera, Dynamics, World, set_payload


class Denied:
    def __getattr__(self, name):
        raise AssertionError(f"Replay tried to read unavailable state: {name}")


class RecordingPort(MotorPort):
    def __init__(self, *args):
        super().__init__(*args)
        self.inputs = deque()
        self.outputs = deque()

    def read(self):
        stamp, data = super().read()
        self.inputs.append((stamp, data.copy()))
        return stamp, data

    def actuate(self, torque, ticks):
        self.outputs.append((ticks, torque.copy()))
        super().actuate(torque, ticks)


class ReplayPort:
    def __init__(self, inputs, outputs):
        self.inputs = inputs
        self.outputs = outputs
        self.torques = self.steps = 0

    def read(self):
        return self.inputs.popleft()

    def actuate(self, torque, ticks):
        expected_ticks, expected = self.outputs.popleft()
        self.torques += 1
        self.steps += ticks
        if ticks != expected_ticks or not np.array_equal(torque, expected):
            raise AssertionError(f"Motor replay differed at update {self.torques}")


class AuditedWorld(World):
    """Whole-mission test fixture. Run in a separate process from a live server."""

    def __init__(self, p, start=0, single=False, seek=False, **options):
        if start or single or seek:
            raise ValueError("Sensor replay starts at the dock")
        with patch.object(drive, "MotorPort", RecordingPort):
            super().__init__(p, 0, False, False, **options)
        try:
            self.frames = deque()
            self.exposures = self.commands = 0
            port = self.robot.walk.port
            self.replay = ReplayPort(port.inputs, port.outputs)
            # Disagree with all the issued signs and movable objects. The
            # robot calibration is identical, the running MjData never shared.
            other = replace(
                p,
                a=3 - p.a,
                b=3 - p.b,
                arrow="right" if p.arrow == "left" else "left",
                lamp=3.4 if p.lamp < 2.2 else 1.0,
                rail=3.4 if p.rail < 2.2 else 1.0,
            )
            peer = self.peer = Session(other, self.cards(other), manual=self.session.manual)
            self.calibration = compile_field(other, loaded=False, full=False)
            with patch.object(drive, "MotorPort", return_value=self.replay):
                peer.robot = Dynamics(self.calibration, Denied(), peer.robot.pose, True)
            peer.sensors = Camera(peer.robot, self.playback, peer.sensors)
            peer.control.navigator_factory = peer.sensors.navigator
            peer.problem = Denied()
            self.check()
        except Exception:
            self.close()
            raise

    def read_rgbd(self, kind):
        bgr, depth = super().read_rgbd(kind)
        self.frames.append((bgr.copy(), depth.copy()))
        self.exposures += 1
        return bgr, depth

    def playback(self, kind):
        return self.frames.popleft()

    def advance(self, confirm=False):
        tick = self.stepcount
        super().advance(confirm)
        if tick == self.stepcount:
            return
        peer = self.peer
        loaded = peer.loaded
        peer.tick(confirm)
        if loaded != peer.loaded:
            idx = self.calibration.body("cargo").id
            set_payload(self.calibration, idx, peer.robot.walk, peer.loaded)
        self.commands += 1
        self.check()

    def check(self):
        s, peer = self.session, self.peer
        if self.frames or self.replay.inputs or self.replay.outputs:
            raise AssertionError(f"Replay consumed different packets at tick {s.ticks}")
        if (
            s.control.step != peer.control.step
            or s.control.error != peer.control.error
            or s.finished != peer.finished
            or s.robot.last != peer.robot.last
            or s.loaded != peer.loaded
            or s.visits != peer.visits
            or s.sensors.labels != peer.sensors.labels
        ):
            raise AssertionError(f"Mission replay differed at tick {s.ticks}")

    def replay_stats(self):
        return {
            "command_ticks": self.commands,
            "motor_updates_with_settle": self.replay.torques,
            "physics_steps_with_settle": self.replay.steps,
            "rgbd_frames": self.exposures,
        }
