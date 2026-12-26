"""Rectified RGB to metric, oriented yellow/road transitions in the body frame."""

import cv2
import numpy as np

from .inertial import attitude
from .local_filter import rotation


def plane(optics, travel):
    """Dynamic ground homography from gravity, measured stance and calibration."""
    fx, fy, cx, cy = optics.intrinsics
    k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])
    body = attitude(travel.roll, travel.pitch)
    centre = body @ optics.position + (0, 0, travel.height)
    ground = np.eye(3)
    ground[:, 2] = -centre
    return k @ optics.rotation @ body.T @ ground


def project(xy, matrix):
    out = xy @ matrix[:, :2].T + matrix[:, 2]
    return out[:, :2] / np.maximum(1.0e-6, out[:, 2:])


# Metric bird's-eye raster. X points forward and Y to the left.
SCALE = 200.0
ROWS, COLS = 320, 400
ORIGIN = np.array([COLS / 2, 390.0])
BEV = np.array([[0, -SCALE, ORIGIN[0]], [-SCALE, 0, ORIGIN[1]], [0, 0, 1.0]])
EMPTY = np.empty((0, 4))


def metres(uv):
    return (ORIGIN - uv)[:, ::-1] / SCALE


def boundaries(dark, yellow):
    """Sample only road touching yellow. Normals always point *into* the road."""
    contours, _ = cv2.findContours(dark, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    result = []
    for contour in contours:
        if len(contour) < 48:
            continue
        uv = contour[:, 0].astype(float)
        # A symmetric spatial window rejects jagged antialiased pixels.
        # Filter both short and long chords to avoid crossing the corner of a T.
        u = np.arange(0, len(uv), 3)
        p = uv[u]
        a = uv[(u + 14) % len(uv)]
        b = uv[u - 14]
        chord = a - b
        norm = np.linalg.norm(chord, axis=1)
        tangent = chord / np.maximum(1.0, norm[:, None])
        normal = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        left = np.rint(p + normal * 4).astype(np.int32)
        right = np.rint(p - normal * 4).astype(np.int32)
        ok = (norm > 24) & (np.linalg.norm((a + b) * 0.5 - p, axis=1) < 3.8)
        for side in (left, right):
            ok &= (side[:, 0] >= 0) & (side[:, 0] < COLS) & (side[:, 1] >= 0) & (side[:, 1] < ROWS)
        ii = np.flatnonzero(ok)
        if not len(ii):
            continue
        q, t = left[ii], right[ii]
        forward = (yellow[q[:, 1], q[:, 0]] > 0) & (dark[t[:, 1], t[:, 0]] > 0)
        backward = (yellow[t[:, 1], t[:, 0]] > 0) & (dark[q[:, 1], q[:, 0]] > 0)
        good = forward | backward
        ids = ii[good]
        if len(ids):
            n = normal[ids, ::-1] * np.where(forward[good, None], 1.0, -1.0)
            result.append(np.column_stack((metres(p[ids]), n)))
    return np.concatenate(result) if result else EMPTY


class Image:
    def __init__(self, bgr, optics, travel, exposure=None):
        if bgr.dtype != np.uint8 or bgr.shape != (optics.size[1], optics.size[0], 3):
            raise ValueError("图像与标定尺寸不匹配")
        self.H = plane(optics, exposure or travel)
        if exposure is not None:
            # Map today's ground coordinates into the exposure frame. This
            # accounts for travel and rotation while the RGB-D pair arrived.
            relative = np.eye(3)
            relative[:2, :2] = rotation(travel.yaw - exposure.yaw)
            relative[:2, 2] = rotation(-exposure.yaw) @ (
                np.array([travel.x - exposure.x, travel.y - exposure.y])
            )
            self.H = self.H @ relative
        warp = BEV @ np.linalg.inv(self.H)
        self.raster = cv2.warpPerspective(bgr, warp, (COLS, ROWS), borderValue=(137, 137, 137))
        hsv = cv2.cvtColor(self.raster, cv2.COLOR_BGR2HSV)
        self.yellow = cv2.inRange(hsv, (16, 100, 95), (39, 255, 255))
        self.dark = cv2.inRange(hsv, (0, 0, 0), (179, 164, 116))
        self.purple = cv2.inRange(hsv, (121, 72, 81), (155, 255, 255))
        self.edges = boundaries(self.dark, self.yellow)


def clearance(depth, optics, travel=None):
    """Nearest obstacle ahead measured from the body origin, in metres.

    On level paint the IMU and leg height define a floor-relative corridor.
    On steps and grades follow the body instead, to avoid treating an uphill
    section in front of the legs as a vertical obstacle.
    """
    width, height = optics.size
    if depth is None or depth.shape != (height, width):
        return None
    fx, fy, cx, cy = optics.intrinsics
    z = depth[::8, ::8].astype(float)
    far, coverage = (5.0, 0.16) if travel is not None else (8.0, 0.10)
    valid = np.isfinite(z) & (z > 0.06) & (z < far)
    if valid.mean() < coverage:
        return None
    v, u = np.nonzero(valid)
    z = z[valid]
    rays = np.column_stack(((8 * u - cx) / fx * z, (8 * v - cy) / fy * z, z))
    xyz = rays @ optics.rotation + optics.position
    if travel is not None:
        xyz = xyz @ attitude(travel.roll, travel.pitch).T
        xyz[:, 2] += travel.height
        half_width, low, high = 0.20, 0.065, 0.50
    else:
        half_width, low, high = 0.19, -0.08, 0.20
    forward, lateral, height = xyz.T
    obstacle = (np.abs(lateral) < half_width) & (height > low) & (height < high) & (forward > 0)
    if obstacle.sum() < 4:
        return float("inf")
    return float(np.partition(forward[obstacle], 3)[3])
