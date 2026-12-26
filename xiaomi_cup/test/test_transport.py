from dataclasses import replace
from math import pi
from time import monotonic, sleep

import pytest

from cup.config import load_config
from cup.model import Command
from cup.transport import Robot, encode, feedback
from cup.wire import localization_lcmt, robot_control_cmd_lcmt, robot_control_response_lcmt

CONFIG = load_config()


def test_wire_contract():
    for message, signature, size in (
        (robot_control_cmd_lcmt, "8ed6c3c52d5f2dea", 124),
        (robot_control_response_lcmt, "90bb53042ddb518e", 64),
        (localization_lcmt, "fc48de06e344fb12", 76),
    ):
        payload = message().encode()
        assert payload[:8].hex() == signature
        assert len(payload) == size
        assert message.decode(payload).encode() == payload
        with pytest.raises(ValueError):
            message.decode(b"bad data" + payload[8:])


def test_commands():
    def unpack(**kw):
        return robot_control_cmd_lcmt.decode(encode(CONFIG, Command(**kw), 128))

    msg = unpack(profile="stones", forward=0.1, yaw=-0.2)
    assert (msg.mode, msg.gait_id, msg.life_count, msg.duration) == (11, 22, 0, 0)
    assert msg.vel_des == pytest.approx((0.1, 0.0, -0.2))
    assert msg.step_height == pytest.approx((0.08, 0.08))
    assert unpack().gait_id == 1
    assert unpack(posture="stand").mode == 12
    assert unpack(posture="lie").mode == 7
    for bad in ({"forward": 0.8}, {"yaw": float("nan")}, {"height": 5.0}):
        with pytest.raises(ValueError):
            unpack(**bad)


def test_feedback():
    m = robot_control_response_lcmt()
    m.mode, m.gait_id = CONFIG.lie
    m.order_process_bar = 99
    assert feedback(CONFIG, m) == ("", "")
    m.order_process_bar = 100
    assert feedback(CONFIG, m) == ("lie", "")
    m.switch_status = 1
    assert feedback(CONFIG, m) == ("", "")
    for value in (2, 3, 4):
        m.switch_status = value
        assert feedback(CONFIG, m)[1]
    m.switch_status = 0
    m.motor_error[3] = 1
    assert feedback(CONFIG, m)[1]


def test_uncommissioned_no_connection():
    with pytest.raises(ValueError):
        Robot(CONFIG, factory=lambda url: pytest.fail("connected before validation"))
    with pytest.raises(ValueError):
        replace(CONFIG, commissioned=True, loaded_height=0.39).require_hardware()


def test_memq_roundtrip_and_watchdog():
    lcm = pytest.importorskip("lcm")
    buses = {}

    def factory(url):
        port = int(url.split(":")[-1].split("?")[0])
        buses[port] = lcm.LCM("memq://")
        return buses[port]

    robot = Robot(replace(CONFIG, commissioned=True, loaded_height=0.36), factory)
    try:
        messages = []
        tx = buses[7671]
        tx.subscribe(
            "robot_control_cmd", lambda _, p: messages.append(robot_control_cmd_lcmt.decode(p))
        )
        assert tx.handle_timeout(5) == 0
        location = localization_lcmt()
        location.timestamp = 1
        location.xyz = [1.0, 2.0, 0.0]
        location.rpy = [pi, 0.0, -0.3]
        buses[7667].publish("global_to_robot", location.encode())
        status = robot_control_response_lcmt()
        status.mode, status.gait_id = CONFIG.stand
        status.order_process_bar = 100
        buses[7670].publish("robot_control_response", status.encode())
        start = monotonic()
        while robot.snapshot().pose_time < 0 or robot.snapshot().status_time < 0:
            assert monotonic() - start < 2.0
            sleep(0.01)
        sample = robot.snapshot()
        assert sample.pose.yaw == pytest.approx(pi - 0.3)
        assert sample.posture == "stand"
        location.xyz = [0.0, 0.0, 0.0]
        buses[7667].publish("global_to_robot", location.encode())
        robot.send(Command(forward=0.18))
        for _ in range(4):
            assert tx.handle_timeout(1000) == 1
        assert messages[0].vel_des[0] == pytest.approx(0.18)
        assert all(m.vel_des == (0.0, 0.0, 0.0) and m.gait_id == 1 for m in messages[1:])
        assert robot.snapshot().pose_time == sample.pose_time
        assert robot.snapshot().fault
        with pytest.raises(RuntimeError):
            robot.send(Command(forward=0.1))
    finally:
        robot.close()
    assert all(not thread.is_alive() for thread in robot.threads)
