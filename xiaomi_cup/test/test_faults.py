from dataclasses import replace
from math import pi

import pytest

from cup.config import load_config
from cup.controller import Controller
from cup.light import LampStop
from cup.model import Command, Pose, Sample, Vision
from cup.motion import Drive
from cup.route import Step
from cup.safety import Watch
from cup.sim import Plant, simulate

CONFIG = load_config()


def test_gait_change_slew_and_stop():
    d = Drive(CONFIG)
    old = d.move("stones", 0.05, 0.2, 1.0)
    new = d.move("crawl", 0.05, 0.2, 1.0)
    assert 0 < old.height - new.height <= 0.00451
    assert 0 < old.lift - new.lift <= 0.00701
    d.move("bay", 0.05, 0.15, 1.0, lateral=0.08)
    stop = d.stop()
    assert stop.lateral == stop.forward == stop.yaw == 0


@pytest.mark.parametrize("walking,expected", [(True, "运动无进展"), (False, "底盘未切入行走模式")])
def test_watch_frozen_feedback(walking, expected):
    w = Watch()
    for i in range(40):
        t = i / 10
        sample = Sample(Pose(0, 0, 0), t, t, walking=walking)
        error = w.check(t, sample, Command(forward=0.2))
        if error:
            break
    assert error == expected


def test_yaw_wrap_and_localization_jump():
    w = Watch()
    cmd = Command()
    assert not w.check(0.1, Sample(Pose(0, 0, pi - 0.01), 0.1, 0.1), cmd)
    assert not w.check(0.2, Sample(Pose(0, 0, -pi + 0.01), 0.2, 0.2), cmd)
    assert w.check(0.3, Sample(Pose(1.0, 0.0, 0.0), 0.3, 0.3), cmd)


def test_lamp_ignores_repeated_frame_and_aborts_drift():
    stop = LampStop(CONFIG)
    v = Vision(0.1, depth_ok=True, light_range=0.62)
    sample = Sample(Pose(0, 0, 0), 0.1, 0.1, vision=v)
    for i in range(10):
        assert stop.step(i * 0.1, sample, True, 0.0, 2.0) == (0.0, "", "")
    for i in range(1, 7):
        v = replace(v, stamp=1.0 + 0.1 * i)
        stop.step(v.stamp, replace(sample, vision=v), True, 0.0, 2.0)
    assert stop.count == 5
    with pytest.raises(ValueError):
        stop.step(1.8, sample, True, 0.07, 2.0)


def test_lamp_stops_if_target_disappears():
    stop = LampStop(CONFIG)
    s = Sample(Pose(0, 0, 0), 0.1, 0.1, vision=Vision(0.1, depth_ok=True, light_range=1.0))
    stop.step(0.1, s, True, 0.0, 2.0)
    distance, _, reason = stop.step(
        0.2, replace(s, vision=Vision(0.2, depth_ok=True)), True, 0.0, 2.0
    )
    assert distance == 0 and reason
    assert stop.step(
        0.3, replace(s, vision=Vision(0.3, depth_ok=True, light_range=1.9)), True, 0.0, 2.0
    )[2]


def test_large_dock_error_aborts():
    c = Controller(CONFIG, 0.0)
    c.step = Step("dock", "bay", 0.0, -0.925, "bay")
    c.reference = 0.0
    c.charger = Pose(0, 0, 0)
    cmd = c.tick(0.1, Sample(Pose(1.0, 0.5, 0.0), 0.1, 0.1))
    assert cmd.forward == 0 and c.error


def test_nonzero_origin_and_heading():
    start = Pose(2.0, -3.0, pi - 0.1)
    p = Plant(2, 1, "right", pose=start)
    simulate(CONFIG, p, dt=0.04)
    assert p.pose.x == pytest.approx(start.x, abs=0.02)
    assert p.pose.y == pytest.approx(start.y, abs=0.02)
    assert p.pose.yaw == pytest.approx(start.yaw, abs=0.02)


def test_braking_envelope_increases_with_speed():
    for speed in (0.0, 0.38):
        c = Controller(CONFIG, 0.0)
        c.step = Step("walk", "road", distance=2.0)
        cmd = c.tick(0.05, Sample(Pose(0.0, 0.0, 0.0), 0.05, 0.05, speed=speed, clearance=0.40))
        assert bool(c.error) == bool(speed)
        assert (cmd.forward > 0) == (speed == 0.0)
