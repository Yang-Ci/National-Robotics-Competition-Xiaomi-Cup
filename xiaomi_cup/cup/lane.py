"""Project map-normal scan lines into the camera and measure both boundaries."""

import cv2
import numpy as np

from .model import Vision

# Sample every centimetre, left-positive. The 60 cm lane has 10 cm yellow borders.
OFFSETS = np.linspace(-0.65, 0.65, 131)


def pixels(model, x, y, width, height):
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


def estimate(mask, stamp, probe, model):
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
    weight = []
    for row, ok in zip(hits, valid):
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
    if len(residuals) < 3:
        return Vision(stamp)
    # Robust consensus across cross-sections, downweighting single-edge estimates.
    residuals = np.asarray(residuals)
    weights = np.asarray(weight)
    deviation = np.abs(residuals - np.median(residuals))
    use = deviation <= max(0.025, 2.5 * np.median(deviation))
    if use.sum() < 3:
        return Vision(stamp)
    correction = np.average(residuals[use], weights=weights[use])
    paired = np.count_nonzero(weights[use] == 1.0) >= 2
    confidence = min(1.0, weights[use].sum() / min(len(hits), 8))
    outer = np.rint(65 + 100 * (probe.expected_offset + np.array([-0.345, 0.345]))).astype(int)
    both_visible = np.count_nonzero(valid[:, outer].all(axis=1)) >= 4
    return Vision(
        stamp,
        offset=float(probe.expected_offset + correction),
        confidence=float(confidence),
        paired=paired,
        both_visible=both_visible,
    )
