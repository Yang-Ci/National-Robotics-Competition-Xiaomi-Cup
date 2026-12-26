"""Survey matching accepts only measured, identifiable static geometry."""

import numpy as np
import pytest

from cup.inertial import Travel
from cup.rig import REFERENCE
from cup.survey import (
    FENCE_Y,
    Alignment,
    Survey,
    YawCalibration,
    arrow_panel,
    profile,
    ramp,
    risers,
    tilt_residual,
    wall_fit,
)


def sample(x=0, y=0):
    return Travel(0.0, x, y, 0.0, 0.0, 0.0, 0.24, 4)


def test_heading_reset_pivots_about_the_current_odometer():
    local = sample(31.0, -8.3)
    registration = Alignment(4.4, -1.2, 1.5)
    old = registration.locate(local)
    registration.correct(local, 0.02, -0.01, -0.017)
    new = registration.locate(local)
    assert new.x == pytest.approx(old.x + 0.02)
    assert new.y == pytest.approx(old.y - 0.01)
    assert new.yaw == pytest.approx(old.yaw - 0.017)
    assert local == sample(31.0, -8.3)


def test_fence_residual_recovers_shift_and_yaw_but_ignores_an_isolated_post():
    along = np.linspace(-0.5, 1.3, 198)
    wall = FENCE_Y + 0.043 - 0.025 * along
    wall[::9] += 0.056  # local occluders
    assert wall_fit(wall, along, FENCE_Y) == pytest.approx((-0.043, 0.025))
    assert wall_fit(wall, along * 0.05, FENCE_Y) is None
    assert wall_fit(wall + 1.0, along, FENCE_Y) is None


@pytest.mark.parametrize("direction,edge", [(0.0, 0.60), (np.pi, 0.90)])
def test_stones_use_riser_faces_and_reject_flat_treads(direction, edge):
    y = np.linspace(-1.35, -0.65, 64)
    z = np.tile(np.linspace(0.01, 0.04, 8), 8)
    x = np.full_like(y, edge - 0.046)
    assert risers(x, y, z, direction) == pytest.approx(0.046)
    assert risers(x, y, np.full_like(z, 0.05), direction) is None
    assert risers(x, y + 2.0, z, direction) is None


def test_one_grade_cannot_constrain_progress_along_a_ramp():
    x = np.linspace(-2.6, -2.0, 140)
    y = np.ones_like(x)
    assert ramp(x, y, profile(x), -2.55) is None
    # On the flat, facing the ramp, its slope breaks that ambiguity.
    assert ramp(x, y, profile(x + 0.037), -3.3) == pytest.approx(0.037)


def test_flat_surface_tilt_is_independent_of_vertical_range_bias():
    x, y = [
        v.ravel() for v in np.meshgrid(np.linspace(-4.3, -3.5, 28), np.linspace(0.68, 1.32, 24))
    ]
    pose = sample(-4.5, 1.0)
    z = 0.023 - 0.003 * (y - pose.y) - 0.004 * (x - pose.x)
    assert tilt_residual(x, y, z, pose) == pytest.approx([0.003 * 0.37, -0.004 * 0.37])
    assert tilt_residual(x, np.ones_like(y), z, pose) is None


def test_missing_out_of_range_or_infinite_cloud_cannot_snap_odometry_to_a_wall():
    survey = Survey(REFERENCE)
    registration = Alignment(0, 0, 0)
    pose = sample(3.8, -0.9)
    for depth in (
        None,
        np.ones((4, 4)),
        *(np.full((480, 640), k) for k in (np.nan, np.inf, 0.0, 8.4)),
    ):
        survey.last = {"north": 0.1}
        assert survey.observe(pose, registration, depth) is None
        assert not survey.last and not survey.counts
        assert registration.locate(pose) == pose


def test_compass_drift_ignores_initial_offset_and_rejected_wall_observations():
    calibration = YawCalibration()
    assert calibration.observe(0, np.nan, 0) is None
    for i in range(151):
        t = i / 5
        removed = 0.00010 * t
        angle = 1.50 + removed + 0.00055 * t
        if i % 17 == 0:
            angle += 0.025
        fitted = calibration.observe(t, angle, removed)
        if i < 80:
            assert fitted is None
    assert fitted == pytest.approx(-0.00055, abs=1e-8)
    assert calibration.observe(t, angle, removed) is None
    assert calibration.observe(t + 125, angle, removed) is None
    impossible = YawCalibration()
    for i in range(141):
        assert impossible.observe(i / 5, 0.01 * i / 5, 0.0) is None


def test_arrow_board_geometry_and_matching_frames():
    # A camera projection with translation and heading error. The reference
    # contains only the sign dimensions, never its printed direction.
    y, h = [
        v.ravel()
        for v in np.meshgrid(np.linspace(-0.295, -0.045, 24), np.linspace(0.605, 0.801, 18))
    ]
    origin = np.array([2.01, -0.176])
    pose = sample(origin[0] - 0.06, origin[1] + 0.09)
    c, s = np.cos(-0.04), np.sin(-0.04)
    points = np.column_stack((np.full_like(y, 1.062), y))
    x, y = ((points - origin) @ np.array([[c, s], [-s, c]]) + [pose.x, pose.y]).T
    delta = arrow_panel(x, y, h, pose)
    assert delta == pytest.approx([0.06, -0.09, 0.04])
    assert arrow_panel(x, y / 2, h, pose) is None
    assert arrow_panel(x, y, h / 2, pose) is None
    assert arrow_panel(x + 0.45, y, h, pose) is None
    x[::2] += 0.05
    assert arrow_panel(x, y, h, pose) is None

    survey = Survey(REFERENCE)
    assert survey.confirm_panel(0.0, delta) is None
    assert survey.confirm_panel(0.5, delta) is None
    assert survey.confirm_panel(0.6, delta + 0.05) is None
    assert survey.confirm_panel(0.7, None) is None
    assert survey.confirm_panel(0.8, delta) is None
    assert survey.confirm_panel(0.9, delta + 0.002) == pytest.approx(delta + 0.001)
    assert survey.confirm_panel(1.0, delta) is None
