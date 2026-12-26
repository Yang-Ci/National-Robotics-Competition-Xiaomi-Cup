"""Exercise the same request handler and vision inputs shipped in the offline page."""

import base64
import json
from itertools import product

import cv2
import numpy as np
import pytest
from simulator import DT, ORIGIN, Problem, Session, handle


def encode(pixels):
    ok, data = cv2.imencode(".png", pixels)
    assert ok
    return base64.b64encode(data).decode("ascii")


def signs(problem):
    cards = {}
    for zone, number in [("A", problem.a), ("B", problem.b)]:
        qr = cv2.QRCodeEncoder_create().encode(f"{zone}-{number}")
        size = 380 // len(qr)
        pixels = np.repeat(np.repeat(qr, size, 0), size, 1)
        result = np.full((400, 400), 255, np.uint8)
        offset = (400 - len(pixels)) // 2
        result[offset : offset + len(pixels), offset : offset + len(pixels)] = pixels
        cards[zone] = encode(result)
    green = np.full((400, 500, 3), 255, np.uint8)
    shape = np.int32(
        [[46, 200], [155, 80], [155, 140], [454, 140], [454, 260], [155, 260], [155, 320]]
    )
    cv2.fillPoly(green, [shape], (16, 236, 0))
    cards["arrow"] = encode(cv2.flip(green, 1) if problem.arrow == "right" else green)
    return cards


@pytest.mark.parametrize("a,b,arrow", product((1, 2), (1, 2), ("left", "right")))
def test_whole_circuit(a, b, arrow):
    problem = Problem(a, b, arrow, 1.0 if a == 1 else 3.4, 1.0 if b == 1 else 3.4)
    sim = Session(problem, signs(problem))
    stops = []
    phases = []
    countdown = []
    bar = []
    while not sim.finished:
        c = sim.control
        if not phases or phases[-1] != sim.phase:
            phases.append(sim.phase)
        if c.step.kind == "wait" and (not stops or stops[-1] != c.step.name):
            stops.append(c.step.name)
            assert sim.down == 1
            assert sim.loaded == c.step.name.endswith("卸货")
        if c.light and c.light.count:
            if not countdown or c.light.count != countdown[-1][0]:
                countdown.append((c.light.count, sim.now, sim.gap()))
            assert sim.robot.speed == 0
        x = ORIGIN - sim.robot.pose.y
        z = 0.925 - sim.robot.pose.x
        if abs(x + 3 + problem.rail) < 0.31 and abs(z - 1) < 0.46:
            assert sim.loaded
            bar.append(c.drive.last.height)
        sim.tick()
    assert not sim.control.error
    assert phases == list(range(14))
    assert sim.sensors.labels == {"A": f"A{a}", "B": f"B{b}", "arrow": arrow}
    assert stops == [
        f"等待确认 A-{a} 取货",
        f"等待确认 B-{b} 卸货",
        f"等待确认 B-{3 - b} 取货",
        f"等待确认 A-{3 - a} 卸货",
    ]
    assert [n for n, _, _ in countdown] == [5, 4, 3, 2, 1]
    assert all(0.3 <= gap <= 0.7 for _, _, gap in countdown)
    assert all(b[1] - a[1] >= 1 for a, b in zip(countdown, countdown[1:]))
    assert bar and max(bar) + 0.236 + 0.0013 <= 0.38
    assert sim.down == 1 and not sim.loaded and sim.visits == 4
    assert sim.control.step.name == "充电中"
    assert abs(sim.robot.pose.x) < 0.02 and abs(sim.robot.pose.y) < 0.02
    assert abs(sim.robot.pose.yaw) < 0.025


def test_start_each_stage_matches_full_run():
    p = Problem(1, 2, "left", 2.4, 2.8)
    baseline = Session(p, signs(p))
    for i in range(len(baseline.stages)):
        expected = baseline.state()
        section = Session(p, signs(p), start=i, single=True)
        actual = section.state()
        assert actual["elapsed"] == 0 and actual["distance"] == 0
        for key in (
            "phase",
            "x",
            "z",
            "yaw",
            "tick",
            "loaded",
            "visits",
            "down",
            "name",
            "recognized",
        ):
            assert actual[key] == expected[key], (i, key)
        assert actual["phase"] == i
        while not section.finished:
            section.tick()
        assert not section.control.error
        if i < 13:
            assert section.paused_at_boundary and section.phase == i + 1
            section.paused_at_boundary = False
            section.single = False
        baseline = section
    assert baseline.control.done


def test_bad_card_does_not_inject_the_selected_answer():
    p = Problem(2, 1, "right", 3.4, 2.8)
    cards = signs(p)
    cards["A"] = encode(np.full((400, 400), 255, np.uint8))
    sim = Session(p, cards, start=1)
    for _ in range(60):
        sim.tick()
    assert sim.control.step.kind == "scan" and sim.control.step.name == "A"
    assert sim.robot.speed == 0
    assert sim.sensors.labels == {}
    assert sim.now - sim.control.entered >= 60 * DT - 1e-6


def test_manual_confirmation_and_continuation():
    params = {"a": 1, "b": 1, "arrow": "right", "lamp": 2.4, "rail": 2.8}

    def request(kind, **kwargs):
        return json.loads(handle(json.dumps(dict(type=kind, **kwargs))))

    data = request(
        "new", problem=params, cards=signs(Problem(**params)), start=1, single=True, manual=True
    )
    assert "A-1" in data["stages"][1]
    f = data["frame"]
    for _ in range(8):
        f = request("advance", steps=128)["frames"][-1]
        if f["waiting"]:
            break
    assert f["waiting"] and f["down"] == 1 and not f["loaded"]
    assert request("advance", steps=25)["frames"][-1]["tick"] == f["tick"]
    f = request("advance", steps=1, confirm=True)["frames"][-1]
    assert f["visits"] == 1 and f["loaded"] and not f["waiting"]
    for _ in range(4):
        f = request("advance", steps=128)["frames"][-1]
        if f["boundary"]:
            break
    assert f["boundary"] and f["phase"] == 2
    resumed = request("continue")["frame"]
    assert not resumed["boundary"] and resumed["tick"] == f["tick"]
    assert request("advance", steps=1)["frames"][0]["tick"] == f["tick"] + 1


@pytest.mark.parametrize("lamp,rail", [(0.9, 2), (2, 3.41), (float("nan"), 2)])
def test_invalid_problem(lamp, rail):
    with pytest.raises(ValueError):
        Problem(1, 2, "left", lamp, rail)
