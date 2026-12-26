"""Arc-length lookahead on the course, with vision residuals in metres."""

from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .model import Pose
from .motion import clamp


def smooth(points):
    """Interpolate the surveyed centreline, then resample it uniformly by arc length."""
    a = np.asarray(points, dtype=float)
    ext = np.vstack((2 * a[0] - a[1], a, 2 * a[-1] - a[-2]))
    p, q, r, s = (ext[i : i + len(a) - 1] for i in range(4))
    u = np.linspace(0.0, 1.0, 20, endpoint=False)[None, :, None]
    sections = q[:, None, :] + 0.5 * u * (
        (r - p)[:, None, :]
        + u * ((2 * p - 5 * q + 4 * r - s)[:, None, :] + u * (3 * q - 3 * r + s - p)[:, None, :])
    )
    poly = np.vstack((sections.reshape(-1, 2), a[-1]))
    length = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(poly, axis=0), axis=1))]
    grid = np.linspace(0.0, length[-1], int(length[-1] / 0.015) + 1)
    return np.column_stack([np.interp(grid, length, column) for column in poly.T]), grid[1]


@dataclass(frozen=True)
class Probe:
    # Cross-sections in robot coordinates. Each row holds x, y, nx, ny.
    sections: np.ndarray
    expected_offset: float
    # Arc distance to the end for every cross-section. Empty on stand-alone probes.
    remaining: tuple = ()
    junction: tuple = ()


class Curve:
    def __init__(self, config, origin: Pose, reference: float, reverse: bool):
        points, self.ds = smooth(config.curve)
        if reverse:
            points = points[::-1]
        c, s = cos(reference), sin(reference)
        self.xy = (points - points[0]) @ np.array([[c, s], [-s, c]]) + [origin.x, origin.y]
        tangent = np.gradient(self.xy, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None]
        self.normals = tangent[:, ::-1] * [-1.0, 1.0]
        self.index = 0
        self.offset = 0.0
        self.cross_track = 0.0
        self.lookahead = config.motion.lookahead
        self.frame = -1.0
        self.last_pair = None
        self.last_exit_sighting = None
        self.junction_frames = 0
        self.junction_stamp = -1.0
        self.in_blind_zone = False
        # The return lane merges into the A apron 50 cm before its centre,
        # the outbound lane into a 15 cm wide transverse stripe at the T.
        self.apron = 0.5 if reverse else 0.0
        self.rectified = bool(config.camera.ground_matrix)
        # Search further than the blind strip in front of the paws. The
        # physical lookahead for steering stays independent of the camera.
        if config.camera.ground_matrix:
            self.stations = np.linspace(0.42, 1.57, 32)
        else:
            self.stations = np.linspace(0.32, 0.95, 16)
        self.probe = None

    @property
    def remaining(self):
        return (len(self.xy) - self.index - 1) * self.ds

    def locate(self, pose: Pose):
        # Local search prevents shortcuts to nearby but much later hairpins.
        position = np.array([pose.x, pose.y])
        segment = self.xy[self.index : self.index + int(0.25 / self.ds) + 1] - position
        self.index += int(np.argmin(np.sum(segment * segment, axis=1)))
        self.cross_track = float(np.linalg.norm(self.xy[self.index] - position))
        c, s = cos(pose.yaw), sin(pose.yaw)
        self.rotation = np.array([[c, -s], [s, c]])
        self.position = position
        idx = self.index + np.rint(self.stations / self.ds).astype(int)
        idx = idx[idx < len(self.xy)]
        sections = np.column_stack(
            ((self.xy[idx] - position) @ self.rotation, self.normals[idx] @ self.rotation)
        )
        junction = ()
        if self.rectified and self.remaining < 2.25:
            normal = self.normals[-1] @ self.rotation
            forward = np.array([normal[1], -normal[0]])
            end = (self.xy[-1] - position) @ self.rotation
            start = end - (self.apron + 0.075) * forward
            junction = (start, normal, forward)
        self.probe = Probe(
            sections, self.offset, tuple((len(self.xy) - 1 - idx) * self.ds), junction
        )

    def incorporate(self, v):
        if v.offset is None or not (-0.23 <= v.offset <= 0.23 and 0.15 <= v.confidence <= 1.0):
            return False
        if v.stamp > self.frame:
            self.frame = v.stamp
            if v.junction:
                self.junction_frames = (
                    1 + self.junction_frames if v.stamp - self.junction_stamp < 0.32 else 1
                )
                self.junction_stamp = v.stamp
            # Confirm the last painted stations, or the junction across
            # them in at least two recent, independently sampled RGB frames.
            painted_end = v.tail_gap is not None and 0 <= v.tail_gap <= self.apron + 0.43
            junction_confirmed = self.junction_frames >= 2 and v.stamp - self.junction_stamp < 2.0
            if painted_end and (v.tail_gap <= 0.15 or junction_confirmed):
                self.last_exit_sighting = v.stamp
            if v.paired or not v.both_visible:
                self.last_pair = v.stamp
            gain = 0.15 + 0.45 * v.confidence
            self.offset += gain * clamp(v.offset - self.offset, 0.08)
        return True

    def exit_observed(self, now):
        if not self.rectified:
            return self.remaining <= 0.54 and 0 <= now - self.frame <= 5.0
        return (
            self.last_exit_sighting is not None
            and self.remaining <= 0.96 + self.apron
            and self.cross_track < 0.10
            and 0 <= now - self.last_exit_sighting <= 10.0 + 6 * self.apron
            and 0 <= now - self.frame <= 8.0 + 6 * self.apron
        )

    def pursuit(self):
        idx = min(len(self.xy) - 1, self.index + round(self.lookahead / self.ds))
        target = self.xy[idx] + self.offset * self.normals[idx]
        x, y = (target - self.position) @ self.rotation
        # Do not chase the last sample around in circles.
        if x <= 0 and self.remaining > 0.10:
            raise ValueError("弯道目标位于机身后方")
        return 2 * y / max(x * x + y * y, 0.28**2)

    @staticmethod
    def speed_scale(v):
        scale = 0.4 + 0.6 * v.confidence
        return min(scale, 1.0 if v.paired else (0.52 if v.both_visible else 0.80))
