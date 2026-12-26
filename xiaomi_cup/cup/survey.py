"""Align drifting leg odometry with observations of surveyed, stationary features."""

from collections import deque
from dataclasses import replace
from math import atan, cos, hypot, radians, sin, tan

import numpy as np

from .inertial import attitude


class Alignment:
    """Rigid SE(2) registration. Corrections cannot jump local servo targets."""

    def __init__(self, x, y, angle):
        self.x, self.y, self.angle = x, y, angle
        self.c, self.s = cos(angle), sin(angle)

    def xy(self, x, y):
        return self.x + self.c * x - self.s * y, self.y + self.s * x + self.c * y

    def locate(self, odometry):
        x, y = self.xy(odometry.x, odometry.y)
        return replace(odometry, x=x, y=y, yaw=self.angle + odometry.yaw)

    def correct(self, odometry, dx, dy, da):
        # Rotate about the *current* estimate, not about a distant start pose.
        x, y = self.xy(odometry.x, odometry.y)
        self.angle += da
        self.c, self.s = cos(self.angle), sin(self.angle)
        a, b = self.xy(odometry.x, odometry.y)
        self.x += x - a + dx
        self.y += y - b + dy


# Field survey, in metres. All features are static. The two movable
# obstacles and the contents of the three signs are deliberately absent.
FENCE_X, FENCE_Y = 10.482, 2.972
GRADE = tan(radians(20))
RUN = 4.0 / 3.0


def profile(x):
    return np.clip(2.0 - abs(x + 1.0), 0, RUN) * GRADE


def wall_fit(normal, tangent, target):
    """Point-to-plane residuals against a straight side of the arena."""
    inlier = abs(normal - target) < 0.28
    if inlier.sum() < 36:
        return None
    r = target - normal[inlier]
    t = tangent[inlier]
    for _ in range(2):
        if len(t) < 30 or np.ptp(t) < 0.55:
            return None
        centred = t - t.mean()
        leverage = centred @ centred
        if leverage < 0.02 * len(t):
            return None
        da = (centred @ r) / leverage
        d = np.median(r - t * da)
        good = abs(r - t * da - d) < 0.018
        if good.mean() < 0.72:
            return None
        r, t = r[good], t[good]
    if abs(da) < 0.13 and abs(d) < 0.20:
        return float(d), float(da)


def risers(x, y, h, heading):
    """Align the visible 5 cm *vertical faces*, not the horizontal treads."""
    first = 0.75 - np.sign(cos(heading)) * 0.15
    i = np.rint((first - x) * 2)
    r = first - 0.5 * i - x
    ok = (i >= 0) & (i <= 7) & (abs(r) < 0.13) & (abs(y + 1) < 0.4) & (h > 0.008) & (h < 0.042)
    if ok.sum() < 15:
        return None
    dx = np.median(r[ok])
    same = ok & (abs(r - dx) < 0.012)
    if same.sum() >= 12 and np.ptp(y[same]) > 0.28 and np.ptp(h[same]) > 0.01:
        return float(np.median(r[same]))


def ramp(x, y, h, east):
    """Only different grades constrain translation. On one plane, coast."""
    slope = (profile(east + 0.16) - profile(east - 0.16)) / 0.32
    local = 2.0 - abs(x + 1)
    other = np.where((local > 0) & (local < RUN), -np.sign(x + 1) * GRADE, 0)
    delta = slope - other
    mask = (
        (abs(y - 1.0) < 0.40)
        & (abs(x - east) < 2.55)
        & (abs(local) > 0.085)
        & (abs(local - RUN) > 0.085)
        & (abs(delta) > 0.255)
    )
    if mask.sum() < 48:
        return None
    r = (profile(x[mask]) - h[mask]) / delta[mask]
    r = r[abs(r) < 0.12]
    if len(r) < 45:
        return None
    dx = float(np.median(r))
    if np.median(abs(r - dx)) < 0.015:
        return dx


def tilt_residual(x, y, h, pose):
    """Fit attitude against planar patches with an unknown translation apiece.

    Fit only interiors of treads or ramp sections. Different heights and
    grades have independent offsets, so a planar range error cannot masquerade
    as a change of attitude.
    """
    east = x - pose.x
    north = y - pose.y
    if abs(pose.y - 1.0) < 0.45:
        local = 2 - abs(x + 1)
        mask = (abs(y - 1) < 0.39) & (abs(local) > 0.10) & (abs(local - RUN) > 0.10)
        grade = np.where((local > 0) & (local < RUN), -np.sign(x + 1) * GRADE, 0.0)
        height = profile(x)
    elif abs(pose.y + 1) < 0.45:
        distance = abs((x + 0.5) % 0.5 - 0.25)
        mask = (abs(y + 1) < 0.39) & (abs(distance - 0.15) > 0.055)
        grade = np.zeros_like(x)
        height = np.where((x > -3) & (x < 1) & (distance < 0.15), 0.05, 0)
    else:
        return None
    mask &= (abs(east) < 2.5) & (abs(h - height) < 0.055)
    if mask.sum() < 100:
        return None
    c, s = cos(pose.yaw), sin(pose.yaw)
    cp, sp = cos(pose.pitch), sin(pose.pitch)
    blocks = []
    for slope in (0.0, GRADE, -GRADE):
        ix = mask & (grade == slope)
        if ix.sum() < 60:
            continue
        fwd = east[ix] + slope * (h[ix] - pose.height)
        across = north[ix]
        roll = cp * (c * across - s * fwd) - sp * slope * across
        pitch = -c * fwd - s * across
        dz = height[ix] - h[ix]
        keep = abs(dz - np.median(dz)) < 0.017
        if keep.sum() >= 50:
            block = np.column_stack((roll, pitch, dz))[keep]
            blocks.append(block - block.mean(axis=0))
    if not blocks:
        return None
    data = np.vstack(blocks)
    design = data[:, :2]
    lhs = design.T @ design
    if np.linalg.det(lhs) < (0.012 * len(data)) ** 2:
        return None
    result = np.linalg.solve(lhs, design.T @ data[:, 2])
    if max(abs(result)) < 0.024:
        return np.clip(result * 0.37, -0.0018, 0.0018)


class YawCalibration:
    """Estimate residual gyro drift from repeated visual heading fixes.

    In straight, visible sections the map-to-odometry rotation compensates
    for drift. Add back the correction already applied to the gyro to estimate
    the sensor's original bias. A constant initial yaw error affects only the
    intercept. Short arcs and the transient on reacquisition are unreliable.
    """

    def __init__(self):
        self.samples = deque(maxlen=380)

    def observe(self, stamp, angle, removed):
        rows = self.samples
        if not np.isfinite((stamp, angle, removed)).all() or (rows and stamp <= rows[-1][0]):
            return None
        rows.append((stamp, removed - angle))
        while rows and stamp - rows[0][0] > 110:
            rows.popleft()
        if len(rows) < 45 or stamp - rows[0][0] < 16:
            return None
        data = np.asarray(rows)
        x, y = (data - data[-1]).T
        for _ in range(2):
            centred = x - x.mean()
            leverage = centred @ centred
            if leverage < 1100:
                return None
            rate = centred @ y / leverage
            residual = y - rate * x
            error = abs(residual - np.median(residual))
            keep = error < max(0.002, 3.7 * np.median(error))
            if keep.sum() < 35:
                return None
            x, y = x[keep], y[keep]
        if abs(rate) < 0.002 and np.median(error) < 0.005:
            return float(rate)
        return None


def arrow_panel(x, y, h, pose):
    """Surveyed 25 x 20 cm sign face. Its printed direction is unknown."""
    face_x, centre_y = 1.062, -0.170
    mask = (abs(x - face_x) < 0.27) & (abs(y - centre_y) < 0.38) & (h > 0.603) & (h < 0.815)
    if mask.sum() < 64:
        return None
    x, y, h = x[mask], y[mask], h[mask]
    # Reject partial faces, narrow posts and unrelated background planes.
    width = np.ptp(np.percentile(y, [1, 99]))
    height = np.ptp(np.percentile(h, [1, 99]))
    if not (0.225 < width < 0.285 and 0.17 < height < 0.218):
        return None
    for _ in range(2):
        ax, ay = x - x.mean(), y - y.mean()
        if ay @ ay < 0.002 * len(ay):
            return None
        slope = (ax @ ay) / (ay @ ay)
        keep = abs(ax - slope * ay) < 0.016
        if keep.mean() < 0.82:
            return None
        x, y = x[keep], y[keep]
    da = atan(slope)
    c, s = cos(da), sin(da)
    east = c * (x - pose.x) - s * (y - pose.y)
    north = s * (x - pose.x) + c * (y - pose.y)
    dx = face_x - pose.x - np.median(east)
    dy = centre_y - pose.y - np.mean(np.percentile(north, [1, 99]))
    if abs(da) < 0.08 and hypot(dx, dy) < 0.20 and np.std(east) < 0.010:
        return np.array([dx, dy, da])
    return None


class Survey:
    """Register a calibrated RGB-D cloud with a limited static survey."""

    def __init__(self, optics):
        self.optics = optics
        self.counts = {}
        self.yaw_calibration = YawCalibration()
        self.previous_panel = None
        self.last = {}
        width, height = optics.size
        fx, fy, cx, cy = optics.intrinsics
        v, u = np.mgrid[0:height:4, 0:width:6]
        self.rays = (
            np.stack(((u + 0.5 - cx) / fx, (v + 0.5 - cy) / fy, np.ones_like(v)), axis=-1)
            @ optics.rotation
        )

    def confirm_panel(self, stamp, measurement):
        previous = self.previous_panel
        self.previous_panel = None if measurement is None else (stamp, measurement)
        if previous is None or measurement is None:
            return None
        dt = stamp - previous[0]
        if 0.0 < dt <= 0.18 and (abs(previous[1] - measurement) < [0.018, 0.018, 0.016]).all():
            self.previous_panel = None
            return 0.5 * (previous[1] + measurement)
        return None

    def observe(self, odometry, alignment, depth, *, arrow_visible=False):
        self.last = {}
        if depth is None or depth.shape != tuple(self.optics.size[::-1]):
            return
        a = depth[::4, ::6]
        valid = np.isfinite(a) & (a > 0.10) & (a < 5.0)
        if valid.sum() < 48:
            return
        pose = alignment.locate(odometry)
        body = self.rays[valid] * a[valid, None] + self.optics.position
        pts = body @ attitude(pose.roll, pose.pitch, pose.yaw).T
        x, y, h = (pts + [pose.x, pose.y, pose.height]).T
        high = (h > 0.065) & (h < 0.375)
        tilt = None
        dx = dy = da = 0.0
        angles = []
        if high.sum() >= 36:
            for axis, pos, w, tangent, limit in (
                ("east", pose.x, x[high], pose.y - y[high], FENCE_X),
                ("north", pose.y, y[high], x[high] - pose.x, FENCE_Y),
            ):
                for target in (-limit, limit):
                    if abs(target - pos) > 5.85:
                        continue
                    fit = wall_fit(w, tangent, target)
                    if fit:
                        shift, angle = fit
                        self.last[axis] = shift
                        angles.append(angle)
                        if axis == "east":
                            dx = shift * 0.48
                        else:
                            dy = shift * 0.48
        if angles:
            da = 0.50 * np.mean(angles)
        if -4.8 < pose.x < 2.5 and abs(cos(pose.yaw)) > 0.88:
            tilt = tilt_residual(x, y, h, pose)
            if tilt is not None:
                self.last["tilt"] = float(np.linalg.norm(tilt))
            if abs(pose.y + 1) < 0.43:
                error = risers(x, y, h, pose.yaw)
                if error is not None:
                    self.last["stones"] = error
                    dx = 0.76 * error
            elif abs(pose.y - 1) < 0.43:
                error = ramp(x, y, h, pose.x)
                if error is not None:
                    self.last["grade"] = error
                    dx = (
                        np.clip(0.32 * error, -0.004, 0.004)
                        if abs(pose.pitch) > 0.04
                        else 0.46 * error
                    )
        # Two independent, concordant observations are required for a
        # stationary map correction. This does not move local leg targets.
        fix = self.confirm_panel(
            odometry.stamp, arrow_panel(x, y, h, pose) if arrow_visible else None
        )
        if fix is not None:
            self.last["panel"] = hypot(*fix[:2])
        if self.last:
            for key in self.last:
                self.counts[key] = self.counts.get(key, 0) + 1
            if fix is None:
                fix = np.clip([dx, dy, da], [-0.025, -0.025, -0.02], [0.025, 0.025, 0.02])
            alignment.correct(odometry, *fix)
        return tilt
