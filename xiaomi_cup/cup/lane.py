"""Project map-normal scan lines into the camera and measure both boundaries."""

import cv2
import numpy as np

from .model import Vision

# Sample every centimetre, left-positive. The 60 cm lane has 10 cm yellow borders.
OFFSETS = np.linspace(-0.65, 0.65, 131)


def pixels(model, x, y, width, height):
    if model.ground_matrix:
        a, b, c, d, e, f, g, h, i = model.ground_matrix
        depth = g * x + h * y + i
        z = np.maximum(depth, 0.01)
        u = np.rint(width * (a * x + b * y + c) / z).astype(int)
        v = np.rint(height * (d * x + e * y + f) / z).astype(int)
        return u, v, (depth > 0.01) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    forward = x - model.camera_x
    distance = np.maximum(forward, 0.01)
    u = np.rint(width * (model.cx - model.fx * y / distance)).astype(int)
    v = np.rint(height * (model.horizon + model.scale / distance)).astype(int)
    return u, v, (forward > 0.01) & (u >= 0) & (u < width) & (v >= 0) & (v < height)


def _edge(row, valid, expected):
    # Match a stripe by its inner edge. Ignore isolated hits and solid yellow patches.
    changes = np.flatnonzero(np.diff(np.r_[0, row, 0]))
    best = None
    for start, end in changes.reshape(-1, 2):
        if not 3 <= end - start <= 19:
            continue
        inner = end - 1 if expected < 0 else start
        inside = inner + (1 if expected < 0 else -1)
        if not (0 <= inside < len(valid) and valid[inside]):
            continue
        error = OFFSETS[inner] - expected
        if abs(error) < 0.18 and (best is None or abs(error) < abs(best)):
            best = error
    return best


def transverse_stripe(mask, model, probe):
    """Look for a transverse yellow bar with dark road on its far side."""
    if not probe.junction:
        return False
    centre, normal, forward = probe.junction
    h, w = mask.shape
    # Allow small longitudinal odometry errors, check actual pixels on
    # both sides of the apron. The reference alone never counts as a hit.
    side = np.linspace(0.45, 0.65, 8)
    delta = np.array([-0.055, 0.0, 0.055])
    q = (
        centre
        + np.array([-1.0, 1.0])[:, None, None, None] * side[None, None, :, None] * normal
        + delta[None, :, None, None] * forward
    )
    u, v, ok = pixels(model, q[..., 0], q[..., 1], w, h)
    other = q + 0.15 * forward
    a, b, valid = pixels(model, other[..., 0], other[..., 1], w, h)
    use = ok & valid
    edges = np.zeros_like(use)
    edges[use] = (mask[v[use], u[use]] > 0) & (mask[b[use], a[use]] == 0)
    return bool(np.any(edges.sum(2) >= 5))


def estimate(mask, stamp, probe, model, *, matches=None):
    """Optionally expose consensus inliers for the simulator's camera overlay.

    Each tuple contains the probe index and left, centre and right offsets
    in metres along its normal. An unobserved boundary stays absent.
    """
    if probe is None or len(probe.sections) < 3:
        return Vision(stamp)
    x, y, nx, ny = probe.sections.T[:, :, None]
    h, w = mask.shape
    u, v, valid = pixels(model, x + nx * OFFSETS, y + ny * OFFSETS, w, h)
    hits = np.zeros_like(valid)
    hits[valid] = mask[v[valid], u[valid]] > 0
    # Close isolated gaps without connecting adjacent road segments.
    hits = cv2.morphologyEx(hits.astype("uint8"), cv2.MORPH_CLOSE, np.ones((1, 3), np.uint8))
    residuals = []
    stations = []
    weight = []
    accepted = [] if matches is not None else None
    for index, (row, ok) in enumerate(zip(hits, valid)):
        left = _edge(row, ok, 0.30 + probe.expected_offset)
        right = _edge(row, ok, -0.30 + probe.expected_offset)
        if left is not None and right is not None:
            if abs(left - right) > 0.10:
                continue
            residuals.append(0.5 * (left + right))
            weight.append(1.0)
        elif left is not None or right is not None:
            residuals.append(left if left is not None else right)
            weight.append(0.45)
        else:
            continue
        stations.append(index)
        if accepted is not None:
            base = probe.expected_offset
            accepted.append(
                (
                    index,
                    None if left is None else base + 0.30 + left,
                    base + residuals[-1],
                    None if right is None else base - 0.30 + right,
                )
            )
    if len(residuals) < 3:
        return Vision(stamp)
    # Robust consensus across cross-sections, downweighting single-edge estimates.
    residuals = np.asarray(residuals)
    weights = np.asarray(weight)
    deviation = np.abs(residuals - np.median(residuals))
    use = deviation <= max(0.025, 2.5 * np.median(deviation))
    if use.sum() < 3:
        return Vision(stamp)
    if matches is not None:
        matches.extend(row for row, keep in zip(accepted, use) if keep)
    correction = np.average(residuals[use], weights=weights[use])
    paired = np.count_nonzero(weights[use] == 1.0) >= 2
    confidence = min(1.0, weights[use].sum() / min(len(hits), 8))
    outer = np.rint(65 + 100 * (probe.expected_offset + np.array([-0.345, 0.345]))).astype(int)
    both_visible = np.count_nonzero(valid[:, outer].all(axis=1)) >= 4
    tail_gap = None
    if probe.remaining:
        # Require a cluster near the mapped exit, not just the farthest hit.
        last_three = np.asarray(stations)[use][-3:]
        tail_gap = float(probe.remaining[last_three[0]])
    return Vision(
        stamp,
        tail_gap=tail_gap,
        junction=transverse_stripe(mask, model, probe),
        offset=float(probe.expected_offset + correction),
        confidence=float(confidence),
        paired=paired,
        both_visible=both_visible,
    )
