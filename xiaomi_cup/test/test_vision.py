import cv2
import numpy as np
import pytest

from cup.camera import Camera
from cup.config import load_config
from cup.depth import front_range, metres, point_cloud
from cup.route import Step
from cup.trajectory import Probe
from cup.vision import bay_label, observe

CONFIG = load_config()
MODEL = CONFIG.camera


def frame():
    return np.zeros((240, 320, 3), np.uint8)


def test_arrows_and_bar():
    a = frame()
    cv2.fillPoly(
        a,
        [
            np.int32(
                [[80, 120], [130, 70], [130, 95], [240, 95], [240, 145], [130, 145], [130, 170]]
            )
        ],
        (0, 255, 0),
    )
    assert observe("arrow", a, 1, MODEL).label == "left"
    assert observe("arrow", cv2.flip(a, 1), 2, MODEL).label == "right"
    a[70:171, 80:241] = (0, 255, 0)
    assert not observe("arrow", a, 3, MODEL).label


def test_valid_labels():
    for k in ["A-1", "a1", " A - 1 "]:
        assert bay_label(k) == "A1"
    for k in ["B-3", "A-12", "A-1 B-1", ""]:
        assert not bay_label(k)


@pytest.mark.parametrize("offset", [-0.06, 0, 0.06])
def test_follow(offset):
    a = frame()
    sections = np.array([[f, 0.0, 0.0, 1.0] for f in np.linspace(0.65, 0.95, 10)])
    probe = Probe(sections, 0.0)
    assert observe("curve", a, 1, MODEL, probe=probe).offset is None
    for v in range(100, 230):
        depth = MODEL.scale / (v / 240 - MODEL.horizon)
        for side in (-1, 1):
            u = [round(320 * (0.5 - MODEL.fx * (offset + side * d) / depth)) for d in (0.30, 0.40)]
            a[v, max(0, min(u)) : max(0, max(u) + 1)] = (0, 255, 255)
    result = observe("curve", a, 2, MODEL, probe=probe)
    assert result.offset == pytest.approx(offset, abs=0.012)
    assert result.paired


def test_depth_units_and_cloud():
    d = metres(np.array([[270, 0], [1000, 2000]], np.uint16), "16UC1")
    assert d[0, 0] == pytest.approx(0.27)
    assert np.isnan(d[0, 1])
    assert np.isnan(metres(np.array([[np.inf]]), "32FC1")[0, 0])
    assert point_cloud(d, (2.0, 2.0, 0.0, 0.0))[1, 1].tolist() == [1.0, 1.0, 2.0]
    with pytest.raises(ValueError):
        metres(d, "rgb8")


def test_registration_and_age():
    a = frame()
    cv2.circle(a, (160, 90), 20, (0, 255, 255), -1)
    d = np.ones(a.shape[:2], np.float32)
    d[80:100, 150:170] = 0.63
    assert not observe("light", a, 1, MODEL, d[:, ::2]).depth_ok
    cam = Camera(MODEL)
    step = Step("light", "黄灯")
    cam.select(step)
    cam.update_depth(1.0, d)
    cam.update_image(1.05, lambda: a)
    assert cam.select(step).light_range == pytest.approx(0.63)
    cam.update_image(1.2, lambda: a)
    assert not cam.select(step).depth_ok
    assert cam.select(Step("scan", "A")).stamp < 0


def test_forward_depth_rejects_speckles():
    z = np.full((240, 320), np.nan, np.float32)
    assert front_range(z) is None
    z.fill(2.0)
    z[100:103, 140:143] = 0.17
    assert front_range(z) == float("inf")
    z[95:130, 130:155] = 0.29
    assert front_range(z) == pytest.approx(0.29)
