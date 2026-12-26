from pathlib import Path

import numpy as np
import pytest
import yaml

from cup.calibrate import fit_camera
from cup.config import load_config


@pytest.mark.parametrize(
    "field,value",
    [
        ("profiles.crawl.speed", float("nan")),
        ("profiles.flat.gait", 0),
        ("motion.stop_gap", 0.2),
        ("camera.yellow_low", [30, 0]),
        ("camera.green_high", [190, 222, 222]),
        ("track.terrain", -1),
        ("curve", [[0, 0], [0, 0]]),
        ("commissioned", "yes"),
        ("stand", [12, -1]),
        ("lie", [12, 0]),
        ("motion.terrain_margin", 0.9),
        ("unknown", 2),
    ],
)
def test_invalid_config_rejected(tmp_path, field, value):
    data = yaml.safe_load(
        (Path(__file__).parents[1] / "cup" / "course.yaml").read_text(encoding="utf8")
    )
    node = data
    *path, key = field.split(".")
    for item in path:
        node = node[item]
    node[key] = value
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf8")
    with pytest.raises(ValueError):
        load_config(path)


def test_calibration_with_outlier():
    pts = [
        [x, y, 640 * (0.50 - 0.53 * y / (x - 0.1)), 480 * (0.28 + 0.20 / (x - 0.1))]
        for x in (0.5, 0.7, 0.9, 1.1)
        for y in (-0.25, 0.0, 0.25)
    ]
    pts[3][2] += 90
    fit = fit_camera(pts, 640, 480, 0.1)
    assert fit.inliers == 11 and fit.rms_pixels < 0.1
    assert fit.projection["fx"] == pytest.approx(0.53, abs=0.001)
    assert fit.projection["scale"] == pytest.approx(0.20, abs=0.001)
    with pytest.raises(ValueError):
        fit_camera(np.zeros((8, 4)), 640, 480, 0.1)
