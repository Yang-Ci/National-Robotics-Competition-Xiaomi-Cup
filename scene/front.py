"""Rectified front RGB reference. No per-device calibration is assumed.

K and the axes are the MiRoboticsLab/cyberdog_miloc fallback for camera 1
(26b92b1, launch/calibration_parser.py). Translation uses RGB_camera_joint
from cyberdog_simulator (da63839, robot.xacro) in body coordinates. The IMU
and the visual body do not have the same origin.
"""

from dataclasses import replace
from math import cos, sin

import numpy as np

from cup.rig import REFERENCE

WIDTH, HEIGHT = REFERENCE.size
FX, FY, CX, CY = REFERENCE.intrinsics
POSITION = REFERENCE.position
ROTATION = REFERENCE.rotation
K = np.array([[FX / WIDTH, 0, CX / WIDTH], [0, FY / HEIGHT, CY / HEIGHT], [0, 0, 1]])


def pose(height, pitch):
    """Body to ground, X forward, Y left, positive pitch nose down."""
    c, s = cos(pitch), sin(pitch)
    body = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    centre = body @ POSITION + (0, 0, height)
    return centre, np.asarray(ROTATION) @ body.T


def camera(model, height, pitch):
    centre, rotation = pose(height, pitch)
    world = np.eye(3)
    world[:, 2] = -centre
    homography = K @ rotation @ world
    return replace(model, ground_matrix=tuple(homography.ravel()))


def description():
    return {
        "size": [WIDTH, HEIGHT],
        "intrinsics": [FX, FY, CX, CY],
        "position": POSITION,
        "rotation": ROTATION,
    }
