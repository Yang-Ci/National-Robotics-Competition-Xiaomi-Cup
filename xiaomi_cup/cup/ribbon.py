"""Fit the recently visible lane in arc length, including steep hairpins."""

from collections import deque

import numpy as np

from .local_filter import nearest

HALF_WIDTH = 0.302
KNOT = 0.15
GRID = np.arange(-0.3, 1.201, 0.015)
KNOTS = np.arange(-0.45, 1.351, KNOT)


def basis(s):
    """Uniform cubic B-spline basis on the local window."""
    t = np.abs(s[:, None] - KNOTS) / KNOT
    return np.where(t < 1, (4 - 6 * t * t + 3 * t**3) / 6, np.maximum(2 - t, 0) ** 3 / 6)


BASIS = basis(GRID)
D2 = np.diff(np.eye(len(KNOTS)), 2, axis=0)
PENALTY = 0.17 * D2.T @ D2 + np.eye(len(KNOTS)) * 1.0e-8


def unit(v):
    return v / np.maximum(1.0e-8, np.linalg.norm(v, axis=-1, keepdims=True))


def parameterize(xy):
    tangent = unit(np.gradient(xy, axis=0))
    length = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    i = int(np.argmin(np.sum(xy * xy, axis=1)))
    return length - length[i] + xy[i] @ tangent[i], tangent


def coordinates(points, ref):
    """Frenet projections on a provisional polynomial or the last measured arc."""
    lengths, tangent = parameterize(ref)
    _, idx = nearest(points, ref)
    delta = points - ref[idx]
    vec = tangent[idx]
    s = lengths[idx] + np.sum(delta * vec, axis=1)
    lateral = delta[:, 1] * vec[:, 0] - delta[:, 0] * vec[:, 1]
    return s, lateral, vec


def ransac(s, residual, rng):
    """Consensus of local quadratic corrections, independent of image row order."""
    n = len(s)
    if n < 6:
        return np.ones(n, bool)
    samples = rng.integers(n, size=(45, 3))
    t = np.sort(s[samples], axis=1)
    triples = samples[np.min(np.diff(t, axis=1), axis=1) > 0.045]
    X = np.column_stack((np.ones(n), s, s * s))
    hypotheses = np.array([[0.0, 0.0, 0.0], [np.median(residual), 0.0, 0.0]])
    pairs = samples[:, :2]
    pairs = pairs[abs(s[pairs[:, 1]] - s[pairs[:, 0]]) > 0.025]
    if len(pairs):
        a, b = pairs.T
        k = (residual[b] - residual[a]) / (s[b] - s[a])
        hypotheses = np.vstack(
            (hypotheses, np.column_stack((residual[a] - k * s[a], k, np.zeros_like(k))))
        )
    if len(triples):
        coefficients = np.linalg.solve(X[triples], residual[triples][..., None])[..., 0]
        hypotheses = np.vstack((hypotheses, coefficients[np.abs(coefficients[:, 2]) < 1.8]))
    error = np.abs(hypotheses @ X.T - residual)
    support = np.maximum(0, 1 - (error / 0.035) ** 2).sum(axis=1)
    return error[support.argmax()] < 0.04


def seed(centres, tangents):
    """Initialize a short visible arc without assuming the first turn's direction."""
    distance = np.linalg.norm(centres, axis=1)
    angle = np.arctan2(centres[:, 1], centres[:, 0])
    forward = tangents * np.where(tangents[:, :1] > 0, 1.0, -1.0)
    heading = np.arctan2(forward[:, 1], forward[:, 0])
    good = (
        (distance > 0.25)
        & (distance < 1.03)
        & (np.abs(angle) < 0.65)
        & (np.abs(heading - 2 * angle) < 0.85)
    )
    if good.sum() < 5:
        return None
    indices = np.flatnonzero(good)
    first = indices[np.argsort(distance[indices])[:10]]
    end = np.median(centres[first], axis=0)
    slope = unit(np.median(forward[first], axis=0))
    span = float(np.linalg.norm(end))
    u = np.clip(GRID[:, None] / span, 0, 1)
    t0 = np.array([1.0, 0.0])
    curve = (3 - 2 * u) * u**2 * end + span * (u * (1 - u) ** 2 * t0 - u**2 * (1 - u) * slope)
    return curve + np.minimum(0, GRID[:, None]) * t0 + np.maximum(0, GRID[:, None] - span) * slope


def bridge(ref, tip, centres, tangents):
    """Reacquire a sharp turn only if BOTH sides agree beyond the measured tip."""
    s, t = parameterize(ref)
    k = int(np.argmin(np.abs(s - tip)))
    anchor, forward = ref[k], t[k]
    delta = centres - anchor
    distance = np.linalg.norm(delta, axis=1)
    along = unit(delta)
    sign = tangents @ forward
    # A common continuation must be reachable from the last measured
    # tangent, facing along the chord rather than across a junction.
    good = (
        (distance > 0.16)
        & (distance < 0.61)
        & (s[k] + distance < 1.14)
        & (along @ forward > 0.76)
        & (np.abs(np.sum(along * tangents, axis=1)) > 0.76)
    )
    a = np.flatnonzero(good & (sign > 0.24))
    b = np.flatnonzero(good & (sign < -0.24))
    if min(len(a), len(b)) < 3:
        return None
    residual, j = nearest(centres[a], centres[b])
    b = b[j]
    same = (residual < 0.04) & (np.sum(tangents[a] * tangents[b], axis=1) < -0.97)
    a, b = a[same], b[same]
    if len(a) < 3 or len(np.unique(b)) < 3 or np.ptp(distance[a]) < 0.04:
        return None
    pick = np.argsort(distance[a])[:6]
    a, b = a[pick], b[pick]
    end = np.median((centres[a] + centres[b]) * 0.5, axis=0)
    heading = unit(np.median(tangents[a] - tangents[b], axis=0))
    # Use the bridge for data association only. The final spline is fit
    # to observed edge samples, without adding synthetic midpoint votes.
    span = float(np.linalg.norm(end - anchor))
    ahead = (s[k:] - s[k])[:, None]
    u = np.clip(ahead / span, 0, 1)
    result = ref.copy()
    result[k:] = (
        anchor
        + (3 - 2 * u) * u**2 * (end - anchor)
        + span * (u * (1 - u) ** 2 * forward - u**2 * (1 - u) * heading)
        + np.maximum(0, ahead - span) * heading
    )
    return result


class Ribbon:
    def __init__(self):
        self.memory = deque(maxlen=100)
        self.trace = None
        self.rng = np.random.default_rng(125)
        self.accepted = np.empty(0, int)
        self.end = 0.0
        self.last_seen = None
        self.last_distance = None
        self.paired = False
        self.inliers = 0
        self.reacquired = 0

    def sample(self, loc):
        if self.trace is None:
            return None
        return loc.body(self.trace)

    def update(self, loc, image, now, opening=None):
        edges = image.edges
        centres = edges[:, :2] + HALF_WIDTH * edges[:, 2:]
        tangents = np.column_stack((edges[:, 3], -edges[:, 2]))
        ref = self.sample(loc)
        self.accepted = np.empty(0, int)
        self.paired = False
        if ref is None:
            ref = seed(centres, tangents)
            if ref is None:
                return
            # At startup the feet are already in the blind zone. Anchor only
            # this first short segment to the current heading, never a map.
            init = ref[min(0.6, np.min(np.linalg.norm(centres, axis=1)) - 0.045) > GRID][::2]
            self.memory.append(
                (loc.distance, now, loc.world(init), unit(np.gradient(init, axis=0)) @ loc.R.T)
            )
        if opening is not None:
            opening.update(loc, image, ref, now)
        if len(centres) and (opening is None or opening.gate is None):
            s, d, t = coordinates(centres, ref)
            cosang = np.sum(t * tangents, axis=1)
            good = (s > 0.09) & (s < 1.12) & (np.abs(d) < 0.14) & (np.abs(cosang) > 0.76)
            # Beyond the end of the measured arc a steep turn can rotate the
            # tangent faster than a linear continuation. Reacquire only near
            # the last supported tip, with a tangent turning toward the point.
            if good.sum() < 8 and self.trace is not None:
                cross = t[:, 0] * tangents[:, 1] - t[:, 1] * tangents[:, 0]
                turning = cross * np.sign(cosang) * d
                good |= (
                    (s > max(0.16, self.end - 0.035))
                    & (s < self.end + 0.33)
                    & (abs(d) < 0.12)
                    & (abs(cosang) > 0.32)
                    & (turning > 0)
                )
            ii = np.flatnonzero(good)
            self.accepted = ii[ransac(s[ii], d[ii], self.rng)]
            if (
                len(self.accepted) < 4
                and self.last_seen is not None
                and now - self.last_seen > 0.24
            ):
                proposal = bridge(ref, self.end, centres, tangents)
                if proposal is not None:
                    s, d, t = coordinates(centres, proposal)
                    cosang = np.sum(t * tangents, axis=1)
                    ii = np.flatnonzero(
                        (s > 0.09) & (s < 1.12) & (np.abs(d) < 0.08) & (np.abs(cosang) > 0.85)
                    )
                    keep = ii[ransac(s[ii], d[ii], self.rng)]
                    if (cosang[keep] > 0).sum() >= 3 and (cosang[keep] < 0).sum() >= 3:
                        ref = proposal
                        self.accepted = keep
                        self.reacquired += 1
            if len(self.accepted) >= 4:
                i = self.accepted
                self.paired = bool((cosang[i] > 0.0).sum() >= 3 and (cosang[i] < 0.0).sum() >= 3)
                self.last_seen = now
                self.last_distance = loc.distance
                if (
                    not self.memory
                    or loc.distance - self.memory[-1][0] > 0.026
                    or len(self.memory) == 1
                ):
                    self.memory.append(
                        (loc.distance, now, loc.world(centres[i]), tangents[i] @ loc.R.T)
                    )
            else:
                self.accepted = np.empty(0, int)
        while self.memory and (
            loc.distance - self.memory[0][0] > 1.56 or now - self.memory[0][1] > 11.0
        ):
            self.memory.popleft()
        samples = [item[2] for item in self.memory]
        slopes = [item[3] for item in self.memory]
        if opening is not None and opening.gate is not None:
            anchors = opening.anchors()
            samples.extend((anchors, anchors, anchors))
            slopes.extend([np.tile(opening.axis, (len(anchors), 1))] * 3)
        if not samples:
            self.trace = None
            return
        cloud = loc.body(np.vstack(samples))
        s, d, reference = coordinates(cloud, ref)
        tangents = np.vstack(slopes) @ loc.R
        tangents *= np.sign(np.sum(tangents * reference, axis=1, keepdims=True))
        good = (s >= GRID[0]) & (s <= GRID[-1]) & (np.abs(d) < 0.10)
        if good.sum() < 6:
            self.trace = None
            return
        s, cloud, d = s[good], cloud[good], d[good]
        self.end = float(np.quantile(s, 0.99))
        self.inliers = len(s)
        # Regularized least squares on the metric samples. Normalize pixel
        # density so a single long, oblique contour cannot dominate the fit.
        bin_id = np.rint((s - GRID[0]) / 0.05).astype(int)
        density = np.bincount(bin_id)[bin_id]
        weights = 1.0 / np.maximum(5.0, density) / (1.0 + (d / 0.045) ** 2)
        B = basis(s)
        W = B.T * weights
        # Hermite observations keep a measured turn at the tip from
        # flattening into a line when its inner boundary is out of view.
        tangent_basis = (basis(s + 0.001) - basis(s - 0.001)) / 0.002
        grad = tangent_basis.T * (weights * 0.096**2)
        control = np.linalg.solve(
            W @ B + grad @ tangent_basis + PENALTY, W @ cloud + grad @ tangents[good]
        )
        self.trace = loc.world(BASIS @ control)
