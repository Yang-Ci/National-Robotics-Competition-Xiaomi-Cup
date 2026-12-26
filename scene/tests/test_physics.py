"""MuJoCo is optional for offline/ROS users. Basic MJCF tests do not need a display."""

import os
import sys
from dataclasses import replace

import cv2
import numpy as np
import pytest

mj = pytest.importorskip("mujoco")

import front  # noqa: E402
from physics.dashboard import Start, ground_map, overlay_pixels  # noqa: E402
from physics.drive import Walk  # noqa: E402
from physics.export import export  # noqa: E402
from physics.field import DEFAULT, compile_field, surface  # noqa: E402
from physics.runtime import Dynamics, World, blind_distance, footprint  # noqa: E402
from simulator import CONFIG  # noqa: E402

from cup.ground_vision import plane  # noqa: E402
from cup.inertial import Travel  # noqa: E402
from cup.lane import pixels  # noqa: E402
from cup.model import Command  # noqa: E402
from cup.rig import REFERENCE  # noqa: E402

render = pytest.mark.skipif(
    sys.platform.startswith("linux")
    and not os.environ.get("DISPLAY")
    and os.environ.get("MUJOCO_GL") not in ("osmesa", "egl"),
    reason="MuJoCo OpenGL context required",
)


@pytest.fixture(scope="module")
def course():
    return compile_field()


def test_portable_xml(tmp_path, course):
    xml = export(tmp_path)
    m = mj.MjModel.from_xml_path(str(xml))
    assert (m.nq, m.nv, m.nu) == (19, 18, 12)
    assert m.opt.timestep == pytest.approx(0.002)
    assert m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
    assert m.nmesh == course.nmesh >= 40
    assert np.array_equal(m.actuator_trnid[:, 0], np.arange(1, 13))
    assert np.allclose(m.key_qpos[0], m.qpos0, atol=1e-7)
    assert np.allclose(m.qpos0[7:], course.qpos0[7:])
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    assert np.allclose(d.site("FL_toe").xpos[2], 0.019, atol=1e-6)
    assert np.isclose(m.geom("height_bar").pos[2] - m.geom("height_bar").size[2], 0.4)
    assert np.isclose(m.geom("yellow_light").pos[2] - m.geom("yellow_light").size[0], 0.6)
    for i in range(8):
        g = m.geom("stone_" + str(i + 1))
        assert np.allclose(g.size * 2, (0.30, 1.0, 0.05))
        assert surface(*g.pos[:2]) == pytest.approx(0.05)
    assert m.cam_resolution[m.camera("front_rgb").id].tolist() == [640, 480]


def test_gravity_contacts_and_torques(course):
    unpowered = mj.MjData(course)
    mj.mj_step(course, unpowered, nstep=100)
    assert unpowered.qpos[2] < 0.20
    d = mj.MjData(course)
    bot = Walk(course, d, 6.5, 0, np.pi / 2, 0.24, ground=surface)
    for _ in range(10):
        bot.advance(Command(height=0.24))
    assert sum(bot.contacts) == pytest.approx(bot.weight, rel=0.05)
    for _ in range(35):
        bot.advance(Command(height=0.24, forward=0.15))
    assert 0.21 < d.qpos[1] < 0.30
    assert abs(d.qpos[2] - 0.24) < 0.01
    assert d.time == pytest.approx(2.25)
    assert not d.qfrc_applied.any() and not d.xfrc_applied.any()
    assert np.any(d.ctrl) and np.all(abs(d.ctrl) <= course.actuator_ctrlrange[:, 1] + 1e-8)


def test_reverse_bay_stays_supported(course):
    # Regression for lateral/vertical oscillations after several reverse strides.
    d = mj.MjData(course)
    bot = Walk(course, d, 6.66, 0, np.pi / 2, 0.24, ground=surface)
    for _ in range(8):
        bot.advance(Command(height=0.24))
    for i in range(106):
        bot.advance(Command("bay", height=0.24, forward=-min((i + 1) * 0.024, 0.17), lift=0.035))
        assert any(bot.contacts)
        assert d.xmat[1, 8] > np.cos(np.deg2rad(4))
    assert -0.94 < d.qpos[1] < -0.80


def test_optical_ground_intersection_uses_actual_lens(course):
    d = mj.MjData(course)
    mj.mj_forward(course, d)
    c = course.camera("front_rgb").id
    position = d.cam_xpos[c]
    near = blind_distance(d, c)
    assert 0.43 < near < 0.48
    assert position[2] == pytest.approx(0.24 + front.POSITION[2])
    reading = Travel(0, 0, 0, 0, 0, 0, 0.24, 4)
    ground_matrix = np.diag([1 / 640, 1 / 480, 1]) @ plane(REFERENCE, reading)
    measured = replace(CONFIG.camera, ground_matrix=tuple(ground_matrix.ravel()))
    assert np.allclose(
        measured.ground_matrix, front.camera(measured, 0.24, 0).ground_matrix, atol=1e-5
    )
    ground = footprint(d, c)
    assert np.linalg.norm(ground[2] - ground[0]) == pytest.approx(near)
    view = (ground[1:4] - d.qpos[:3]) @ d.xmat[1].reshape(3, 3)
    u, v, _ = pixels(measured, view[:, 0], view[:, 1], 640, 480)
    assert u.tolist() == [0, 320, 639]
    assert v.tolist() == [479, 479, 479]
    assert not pixels(measured, np.array([0.50]), np.array([0.0]), 640, 480)[2].any()


def test_setup_rejects_invalid_scan_and_nonfinite_position():
    from dataclasses import asdict

    with pytest.raises(ValueError):
        Start.parse(asdict(replace(Start(), start=5)))
    with pytest.raises(ValueError):
        replace(DEFAULT, lamp=float("nan"))


@render
def test_missing_rgb_stops_even_with_a_recent_fit():
    cv2.setNumThreads(1)
    with World() as w:
        for _ in range(30):
            w.advance()
        assert w.session.control.navigator.path.trace is not None
        assert w.robot.last.forward > 0.1
        assert len(w.eyes.lanes()["rows"]) > 0
        assert w.eyes.image.shape == (480, 640, 3)
        assert w.eyes.samples == 15
        w.render_sensor = lambda: np.zeros((480, 640, 3), np.uint8)
        w.advance()
        assert w.robot.last.forward == 0
        for _ in range(36):
            w.advance()
        assert w.session.control.error == "前摄图像无效"
        assert w.robot.last.forward == 0


@render
def test_marker_pixels_are_the_source_of_the_vote():
    cv2.setNumThreads(1)
    with World(start=1, seek=False) as w:
        sensor = w.render_sensor
        w.render_sensor = lambda: np.full((480, 640, 3), 220, np.uint8)
        for _ in range(13):
            w.advance()
        assert w.session.control.step.name == "A" and not w.eyes.labels
        w.render_sensor = sensor
        for _ in range(15):
            w.advance()
        assert w.eyes.labels["A"] == "A1"
        assert w.session.control.step.kind == "say"


@render
def test_nearest_lamp_and_depth_stop():
    cv2.setNumThreads(1)
    with World(replace(DEFAULT, arrow="right", lamp=1.0), start=5, seek=False) as w:
        counts = []
        for _ in range(225):
            w.advance()
            c = w.session.control
            assert not c.error
            if c.light.count and (not counts or c.light.count != counts[-1][0]):
                counts.append((c.light.count, w.d.time))
                assert 0.3 < w.session.gap() < 0.7
                assert w.eyes.depth.shape == (480, 640)
                assert abs(w.eyes.range_gap - w.session.gap()) < 0.05
            if c.light.complete:
                break
        assert [k for k, t in counts] == [5, 4, 3, 2, 1]
        assert all(b[1] - a[1] > 0.999 for a, b in zip(counts, counts[1:]))
        assert c.light.complete


@render
def test_payload_change_preserves_camera_and_running_state():
    cv2.setNumThreads(1)
    with World() as w:
        for _ in range(8):
            w.advance()
        pose = w.d.qpos.copy()
        velocity = w.d.qvel.copy()
        extent = w.m.stat.extent
        centre = w.m.stat.center.copy()
        original = w.render_sensor().astype(float)
        # Compare the rendered OpenGL frustum to the lens calibration. A centred
        # symmetric field of view would miss the principal point by 10 pixels.
        rays = np.array([(0.0, 0.0, -1.0), (-0.48, 0.2, -1.0), (0.21, -0.35, -1.0)])
        points = w.d.cam_xpos[w.cam] + rays @ w.d.cam_xmat[w.cam].reshape(3, 3).T
        uv = rays[:, :2] * [front.FX, -front.FY] + [front.CX, front.CY]
        assert np.allclose(overlay_pixels(w.sensor, points), uv, atol=0.25)
        # Picking at image row 479 must recover the same ground distance as the
        # analytic lower-centre ray, in metres measured from the lens footprint.
        origin = w.d.cam_xpos[w.cam].copy()
        origin[2] = 0
        maps = ground_map(w.sensor, origin)
        xy = np.array(maps["floor"]) @ [320, 479, 1]
        xy /= xy[2]
        assert np.linalg.norm(xy[:2]) == pytest.approx(blind_distance(w.d, w.cam), abs=0.001)
        assert np.allclose(np.array(maps["screen"]) @ np.array(maps["floor"]), np.eye(3))
        mass = w.robot.walk.mass
        for loaded in (False, True):
            w.load(loaded)
            rgb = w.render_sensor()
            assert w.m.stat.extent == extent
            assert np.array_equal(w.m.stat.center, centre)
            assert w.sensor.scene.camera[0].frustum_near == pytest.approx(0.02)
            assert w.sensor.scene.camera[0].frustum_far == pytest.approx(80)
            assert np.array_equal(w.d.qpos, pose)
            assert np.array_equal(w.d.qvel, velocity)
            assert w.robot.walk.mass == pytest.approx(mass - (0.0 if loaded else 0.0405))
            assert np.mean(abs(rgb - original)) < 0.5


def test_obstacle_validation_covers_both_ways_and_all_slider_values():
    from physics.validate import obstacle_trials

    stages = list(obstacle_trials())
    assert len(stages) == 100
    for arrow in ("right", "left"):
        for name in ("lamp", "rail"):
            outbound = (name == "lamp") == (arrow == "right")
            points = [
                getattr(p, name)
                for p, stage, single in stages
                if single and p.arrow == arrow and stage == (5 if outbound else 9)
            ]
            assert sorted(points) == [v / 10 for v in range(10, 35)]


@pytest.mark.parametrize("x,yaw", [(-2.90, np.pi), (0.905, 0.0)])
def test_start_across_the_slope_transition(course, x, yaw):
    d = mj.MjData(course)
    bot = Walk(course, d, x, 1.0, yaw, 0.24, ground=surface)
    assert 0.20 < bot.pitch < 0.35
    assert np.allclose(d.site_xpos[bot.toes], bot.feet, atol=1e-6)
    for _ in range(6):
        bot.advance(Command(height=0.24))
    assert min(bot.contacts) > 10
    assert np.linalg.norm(d.qvel[:6]) < 0.01


@render
def test_standalone_light_slope_exit_remains_stable():
    # Before initialising to the grade, the distant lamp could flash into and
    # out of the top row and induce a stop/start on a rocking base.
    cv2.setNumThreads(1)
    with World(replace(DEFAULT, arrow="right", lamp=3.0), start=5, seek=False) as w:
        for _ in range(76):
            w.advance()
            assert not w.session.control.error
            assert abs(np.arctan2(w.d.xmat[1, 7], w.d.xmat[1, 8])) < np.deg2rad(5)
        assert w.d.qpos[0] < -3.4


@render
@pytest.mark.parametrize("stage", [2, 11])
def test_curve_has_no_global_input(monkeypatch, stage):
    from cup import controller
    from cup.onboard import Navigator

    def forbidden(*args, **kwargs):
        pytest.fail("onboard policy requested simulator truth or a planned lane")

    cv2.setNumThreads(1)
    monkeypatch.setattr(controller, "Curve", forbidden)
    with World(start=stage, seek=True, full=False) as w:
        monkeypatch.setattr(Dynamics, "pose", property(forbidden))
        monkeypatch.setattr(Dynamics, "clearance", forbidden)
        monkeypatch.setattr(w.robot.walk, "terrain", forbidden)
        # Replay the exact same *sensor packets* into a new, isolated pilot.
        pilot = Navigator(REFERENCE)
        ctl = w.session.control
        real_step = ctl._onboard
        count = 0

        def paired(now, dt, sample):
            nonlocal count
            from cup.model import Pose

            bad_pose = Pose(float("nan"), 123.0, -456.0)
            expected = pilot.step(now, dt, sample.vision.onboard)
            cmd = real_step(now, dt, replace(sample, pose=bad_pose))
            assert cmd == expected
            count += 1
            return cmd

        monkeypatch.setattr(ctl, "_onboard", paired)
        for _ in range(62):
            w.advance()
        assert not ctl.error
        assert count == 62 and pilot.loc.updates > 10
        assert w.robot.walk.feedback.local is not w.d
        assert ctl.curve is None and ctl.probe is None
        assert np.linalg.norm(w.robot.walk.feedback.local.qpos[:2]) < 1.0
        assert w.robot.last.forward > 0.05
        assert w.eyes.last.onboard.bgr.shape == (480, 640, 3)


@render
def test_invalid_depth_and_blocked_lane_stop():
    cv2.setNumThreads(1)
    with World(full=False) as w:
        for _ in range(26):
            w.advance()
        assert w.robot.last.forward > 0.05
        w.render_depth = lambda: np.full((480, 640), np.nan, dtype=np.float32)
        w.advance()
        assert w.robot.last.forward == 0 and w.session.control.navigator.reason == "前向深度无效"
        w.render_depth = lambda: np.full((480, 640), 0.11, dtype=np.float32)
        w.advance()
        w.advance()
        assert w.robot.last.forward == 0 and w.session.control.error == "前方净空不足"
