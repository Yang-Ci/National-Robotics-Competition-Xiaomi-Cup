from dataclasses import replace
from itertools import product
from math import hypot, pi

import pytest

from cup.config import load_config
from cup.controller import Controller
from cup.model import Pose, Sample, Vision
from cup.motion import Drive, wrap
from cup.route import Step, walk
from cup.sim import Plant, simulate

CONFIG = load_config()


@pytest.mark.parametrize("a,b,direction", product((1, 2), (1, 2), ("left", "right")))
def test_complete_mission(a, b, direction):
    plant = Plant(a, b, direction)
    log = simulate(CONFIG, plant)
    waits = [name for _, kind, name in log if kind == "wait"]
    assert waits == [
        f"等待确认 A-{a} 取货",
        f"等待确认 B-{b} 卸货",
        f"等待确认 B-{3 - b} 取货",
        f"等待确认 A-{3 - a} 卸货",
    ]
    assert [name for _, kind, name in log if kind == "charge"] == ["检测充电线"]
    assert [name for _, kind, name in log if kind == "curve"] == ["去程 S 弯", "返程 S 弯"]
    expected = (
        ["石板", "限高杆", "黄灯", "坡道"]
        if direction == "left"
        else ["坡道", "黄灯", "限高杆", "石板"]
    )
    assert [name for _, _, name in log if name in expected] == expected
    spoken = [name for _, kind, name in log if kind == "speech"]
    assert spoken[:2] == [f"A区库位{a}", "左侧路线" if direction == "left" else "右侧路线"]
    assert f"B区库位{b}" in spoken and spoken[-1] == "充电中"
    assert [name for name in spoken if name.isdigit()] == list("54321")
    assert log[-1][0] < 900
    assert (
        hypot(plant.pose.x, plant.pose.y) < 0.02
        and abs(plant.pose.yaw) < 0.02
        and plant.posture == "lie"
    )


def machine_at(kind, name="", distance=3.0):
    c = Controller(CONFIG, 0.0)

    def plan():
        yield (
            walk(name, 0.0, distance, "light", "light")
            if kind == "light"
            else Step(kind, name, 0.0, distance)
        )
        yield Step("say", "next")

    c.plan = plan()
    c.step = next(c.plan)
    c._reset()
    return c


def sample(t, **kw):
    return replace(Sample(Pose(0.0, 0.0, 0.0), t, t), **kw)


def test_safety_inputs_override_nonzero_speed():
    for fault in (
        {"pose_time": -0.5},
        {"status_time": -0.5},
        {"fault": "estop"},
        {"pose": Pose(float("nan"), 0, 0)},
        {"pose": Pose(0, 0.36, 0)},
    ):
        c = machine_at("walk")
        assert c.tick(0.1, sample(0.1)).forward > 0
        assert c.tick(0.2, sample(0.2, **fault)).forward == 0
        assert c.done and c.error
        assert c.tick(0.3, sample(0.3)).forward == 0


def test_no_stale_or_wrong_bay_votes():
    c = machine_at("scan", "A")
    for i, label in enumerate(["B1", "B1", "B1", "A1", "A2", "A2", "A2"]):
        t = (i + 1) * 0.05
        s = sample(t, vision=Vision(t, label))
        assert c.step.kind == "scan"
        c.tick(t, s)
        c.tick(t + 0.01, s)
    assert c.step.name == "next"


def test_confirmation_and_feedback_required():
    c = machine_at("wait")
    c.tick(0.1, sample(0.1, posture="lie"))
    assert c.step.kind == "wait"
    c.tick(0.2, sample(0.2, posture="lie", confirmed=True))
    assert c.step.name == "next"
    c = machine_at("wait")
    c.tick(0.1, sample(0.1, confirmed=True))
    assert c.error
    c = machine_at("lie")
    for i in range(60):
        c.tick(i / 10, sample(i / 10, confirmed=True))
    assert c.step.kind == "lie"
    for i in range(60, 65):
        c.tick(i / 10, sample(i / 10, posture="lie"))
    assert c.step.name == "next"


@pytest.mark.parametrize("kind", ["curve", "light"])
def test_lost_input_brakes_and_expires(kind):
    c = machine_at(kind)
    vision = Vision(0.1, offset=0.0, confidence=1.0, paired=True, depth_ok=True, light_range=1.8)
    assert c.tick(0.1, sample(0.1, vision=vision)).forward > 0
    for i in range(2, 18):
        cmd = c.tick(i / 10, sample(i / 10))
        assert cmd.forward == cmd.yaw == 0
    assert c.error


@pytest.mark.parametrize("position", [1.0, 2.5, 4.4])
def test_countdown_at_front_foot(position):
    c = machine_at("light", distance=4.5)
    p = Plant(1, 1, "left", position)
    times = []
    for i in range(1200):
        t = i * 0.05
        cmd = c.tick(t, p.sample(t, c))
        if cmd.speech:
            times.append(t)
        if times and cmd.forward:
            assert t - times[0] >= 5.0
            break
        if times:
            assert 0.30 <= position - p.pose.x <= 0.70
        p.advance(cmd, 0.05)
    assert len(times) == 5 and all(b - a >= 1 for a, b in zip(times, times[1:]))


def test_missing_light_and_close_light_fail():
    c = machine_at("light", distance=0.01)
    c.tick(0.1, sample(0.1, vision=Vision(0.1, depth_ok=True)))
    assert c.error
    c = machine_at("light")
    cmd = c.tick(0.1, sample(0.1, vision=Vision(0.1, depth_ok=True, light_range=0.25)))
    assert cmd.forward == 0 and c.error


def test_slew_wrap_and_cancel():
    d = Drive(CONFIG)
    first = d.move("flat", 0.05, 1.0, 1.0)
    assert first.forward <= 0.024 and first.yaw <= 0.13
    assert wrap(-2 * pi + 0.1) == pytest.approx(0.1)
    c = machine_at("walk")
    c.tick(0.05, sample(0.05))
    assert c.abort("cancel").forward == 0
    assert c.tick(0.1, sample(0.1)).forward == 0


def test_time_guards():
    for when in (0.26, 900):
        c = machine_at("walk")
        c.previous = 0 if when < 1 else when - 0.01
        c.tick(when, sample(when))
        assert c.error
