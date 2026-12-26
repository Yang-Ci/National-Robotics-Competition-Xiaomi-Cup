"""Camera intrinsics and body extrinsics shared by the two sensor adapters."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class Optics:
    size: tuple
    intrinsics: tuple
    position: tuple
    rotation: tuple

    def __post_init__(self):
        w, h = self.size
        fx, fy, cx, cy = self.intrinsics
        R = np.asarray(self.rotation, dtype=float)
        p = np.asarray(self.position, dtype=float)
        if not (
            type(w) is int
            and type(h) is int
            and w >= 160
            and h >= 120
            and 0.25 * w < fx < 4 * w
            and 0.25 * h < fy < 4 * h
            and 0 < cx < w
            and 0 < cy < h
            and R.shape == (3, 3)
            and np.allclose(R @ R.T, np.eye(3), atol=0.005)
            and np.linalg.det(R) > 0.99
            and p.shape == (3,)
            and np.linalg.norm(p) < 0.8
        ):
            raise ValueError("前摄标定无效")


# MiLOC public camera-1 fallback and RGB_camera_joint. These are reference
# values, not a per-device calibration. The images must already be rectified.
REFERENCE = Optics(
    (640, 480),
    (457.55644572907505, 457.190400941217, 322.2551003474975, 229.56894408223258),
    (0.27576, 0.0, 0.125794),
    (
        (-0.01231423, -0.9998885, -0.00844572),
        (-0.17892178, 0.01051341, -0.98380713),
        (0.98378624, -0.01060371, -0.17903129),
    ),
)


def load_optics(path):
    if not path:
        return REFERENCE
    data = yaml.safe_load(Path(path).read_text(encoding="utf8"))
    return Optics(**data)
