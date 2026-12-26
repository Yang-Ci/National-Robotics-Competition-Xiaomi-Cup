"""Onboard data contract, stale sensors, local geometry and actuator envelopes."""

from dataclasses import replace
from math import cos, sin

import cv2
import numpy as np
import pytest

from cup.camera import Camera
from cup.config import load_config
from cup.ground_vision import Image, plane, project
from cup.inertial import Travel, attitude
from cup.local_filter import LocalFilter
from cup.onboard import Navigator, Reading
from cup.platform_sensors import BodyStream, LaneSource, floor_height
from cup.preview_control import MPC, N
from cup.ribbon import GRID, basis, bridge, coordinates, ransac
from cup.rig import REFERENCE, load_optics
from cup.route import Step

T = Travel(0.0, 0.0, 0.0, 0.0, 0.0, 0.21, 0.216, 4)


def ground_depth(t):
    w, h = REFERENCE.size
    fx, fy, cx, cy = REFERENCE.intrinsics
    rows, cols = np.mgrid[0:h, 0:w]
    rays = np.stack(((cols - cx) / fx, (rows - cy) / fy, np.ones((h, w))), axis=-1)
    vertical = attitude(t.roll, t.pitch)[2]
    z = -(t.height + vertical @ REFERENCE.position) / (rays @ REFERENCE.rotation @ vertical)
    return np.where(z > 0.04, z, np.nan).astype(np.float32)


def stripes(t, side, paired=True):
    """Synthetic lane in a camera frame. No reference trajectory in the pilot."""
    bgr = np.full((480, 640, 3), (53, 43, 34), np.uint8)
    H = plane(REFERENCE, t)
    for y in (side - 0.30, side + 0.30) if paired else (side - 0.30,):
        y2 = y + (0.10 if y > 0 else -0.10)
        xy = np.array([[0.49, y], [2.4, y], [2.4, y2], [0.49, y2]])
        cv2.fillConvexPoly(bgr, np.int32(project(xy, H)), (3, 191, 255))
    return bgr


@pytest.mark.parametrize("sign", [-1, 1])
def test_sensor_only_lateral_correction(sign):
    depth = ground_depth(T)
    bgr = stripes(T, 0.065 * sign, False)
    ctrl = Navigator(REFERENCE)
    for i in range(28):
        now = i * 0.05
        t = replace(T, stamp=now, x=200 + now * 0.08, y=-85, yaw=0.0)
        cmd = ctrl.step(now, 0.05, Reading(t, bgr, depth))
    assert not ctrl.error
    assert ctrl.path.accepted.size > 0 and not ctrl.path.paired
    assert cmd.forward > 0 and sign * cmd.yaw > 0.01
    assert ctrl.loc.distance < 0.2


def test_depth_plane_latency_and_body_only_transport():
    t = replace(T, roll=0.075, pitch=0.17)
    depth = ground_depth(t)
    assert floor_height(depth, REFERENCE, t) == pytest.approx(t.height, abs=0.001)
    assert floor_height(depth * 0, REFERENCE, t) is None
    stream = BodyStream()
    for k in range(7):
        stream.add(4.0 + k * 0.02, t.roll, t.pitch, [0.0, 0.0, 0.27], [0.2, 0.0, 0.0])
    source = LaneSource(REFERENCE)
    bgr = stripes(t, 0.0)
    packet = source.sample(stream.pair, (4.08, bgr, depth))
    assert packet.exposure.stamp == pytest.approx(4.08)
    assert packet.travel.stamp == pytest.approx(4.12)
    assert packet.travel.x == pytest.approx(0.024, abs=0.001)
    assert packet.travel.yaw == pytest.approx(0.0324, abs=0.001)
    assert packet.exposure.height == pytest.approx(t.height, abs=0.001)
    assert source.sample(stream.pair, (4.08, bgr, depth)).bgr is None
    im = Image(bgr, REFERENCE, packet.travel, packet.exposure)
    point = np.array([[0.83, 0.13]])

    def R(a):
        return np.array([[cos(a), sin(a)], [-sin(a), cos(a)]])

    here, then = packet.travel, packet.exposure
    previous = (point @ R(here.yaw) + [here.x - then.x, here.y - then.y]) @ R(then.yaw).T
    assert np.allclose(project(point, im.H), project(previous, plane(REFERENCE, then)))


def test_no_reuse_of_old_frames_across_camera_stages():
    cam = Camera(load_config().camera)
    step = Step("curve", "S")
    assert cam.select(step, onboard=True) == (None, None, None)
    depth = ground_depth(T)
    bgr = stripes(T, 0.0)
    cam.update_depth(0.92, depth)
    cam.update_image(1.01, lambda: bgr)
    assert cam.select(step, onboard=True)[2] is None
    cam.update_depth(1.1, depth)
    cam.update_image(1.12, lambda: bgr)
    stamp, image, z = cam.select(step, onboard=True)
    assert stamp == 1.12 and image is bgr and z is depth
    cam.select(Step("wait", "wait"))
    assert cam.select(step, onboard=True) == (None, None, None)


def test_stale_rgb_and_lost_imu_fail_closed():
    nav = Navigator(REFERENCE)
    bgr, depth = stripes(T, 0.0), ground_depth(T)
    for i in range(21):
        t = replace(T, stamp=i * 0.05)
        cmd = nav.step(t.stamp, 0.05, Reading(t, bgr, depth))
    assert cmd.forward > 0
    for j in range(1, 7):
        t = replace(T, stamp=1.0 + j * 0.05)
        cmd = nav.step(t.stamp, 0.05, Reading(t))
    assert cmd.forward == cmd.yaw == 0 and nav.reason == "前摄图像超时"
    assert nav.step(t.stamp + 0.15, 0.05, Reading(t)).forward == 0
    assert nav.error


def test_visual_ekf_does_not_invent_motion_along_a_straight_edge():
    loc = LocalFilter()
    loc.predict(T)
    x = np.arange(0.55, 1.45, 0.015)
    edges = np.column_stack([x, np.full_like(x, -0.30), np.zeros_like(x), np.ones_like(x)])
    loc.correct(edges)
    loc.predict(replace(T, stamp=0.05, x=0.012))
    before = loc.P.copy()
    displaced = edges.copy()
    displaced[:, 1] -= 0.01
    loc.correct(displaced)
    assert loc.updates == 1 and loc.matches > 15
    assert loc.state[0] == pytest.approx(0.012)
    assert 0.0 < loc.state[1] < 0.01
    assert np.linalg.eigvalsh(loc.P).min() > 0
    assert np.trace(loc.P) < np.trace(before)


def test_ransac_and_spline_outliers():
    x = np.linspace(0.3, 1.0, 60)
    residual = 0.04 - 0.15 * x + 0.17 * x * x
    residual[::3] += 0.105
    valid = ransac(x, residual, np.random.default_rng(30))
    assert valid.sum() == 40 and not valid[::3].any()
    assert np.allclose(basis(GRID).sum(axis=1), 1.0)


def test_mpc_rate_and_speed_limits_both_ways():
    m = MPC()
    for k in (1.0, -1.0, 1.0, -1.0):
        path = np.column_stack((np.sin(2 * GRID) / 2, k * ((1 - np.cos(2 * GRID)) / 2 + 0.06)))
        for _ in range(16):
            prev = (m.v, m.w)
            v, w = m.step(path, 0.05)
            assert 0 <= v <= 0.23 and abs(w) <= 1.1
            assert abs(v - prev[0]) <= 0.024001 and abs(w - prev[1]) <= 0.130001
            assert m.plan.shape == (N, 2)
        assert w * k > 0


def test_bad_calibration_rejected():
    assert load_optics("") is REFERENCE
    with pytest.raises(ValueError):
        replace(REFERENCE, intrinsics=(0.0, 0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        replace(REFERENCE, rotation=np.zeros((3, 3)))


@pytest.mark.parametrize("direction", [-1, 1])
def test_missing_bend_needs_two_agreeing_edges(direction):
    # The last observed segment points forwards. Both edges resume 45 cm
    # later with a different heading, beyond the regular association window.
    ref = np.column_stack((GRID, np.zeros_like(GRID)))
    angle = direction * np.linspace(0.80, 1.02, 9)
    t = np.column_stack((np.cos(angle), np.sin(angle)))
    centre = np.column_stack((0.4 + direction * 0.55 * t[:, 1], direction * 0.55 * (1 - t[:, 0])))
    both = np.vstack((centre, centre + [0, 0.008]))
    tangents = np.vstack((t, -t))
    joined = bridge(ref, 0.4, both, tangents)
    assert joined is not None
    assert np.allclose(joined[GRID < 0.38], ref[GRID < 0.38])
    _, errors, _ = coordinates(centre, joined)
    assert max(abs(errors)) < 0.02
    assert bridge(ref, 0.4, centre, t) is None
    assert bridge(ref, 0.4, both, np.vstack((t, t))) is None
    assert bridge(ref, 0.4, np.vstack((centre, centre + [0, 0.16])), tangents) is None
    assert bridge(ref, 0.4, both + [0.55, 0], tangents) is None
