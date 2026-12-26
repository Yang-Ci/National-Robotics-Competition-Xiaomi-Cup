"""Aligned optical depth in metres. Invalid values remain unknown."""

import cv2
import numpy as np


def metres(image, encoding):
    if encoding not in ("16UC1", "32FC1") or image.ndim != 2:
        raise ValueError("unsupported depth image")
    z = image.astype(np.float32)
    if encoding == "16UC1":
        z *= 0.001
    z[~np.isfinite(z) | (z < 0.08) | (z > 8.0)] = np.nan
    return z


def point_cloud(depth, intrinsics):
    """Back-project an organized metric optical-frame point cloud, preserving holes."""
    fx, fy, cx, cy = intrinsics
    if not (fx > 0 and fy > 0):
        raise ValueError("camera intrinsics")
    v, u = np.indices(depth.shape, dtype=np.float32)
    return np.stack(((u - cx) * depth / fx, (v - cy) * depth / fy, depth), axis=-1)


def front_range(depth):
    """Nearest connected patch in the central, body-height image band."""
    h, w = depth.shape
    band = depth[int(0.38 * h) : int(0.61 * h) : 2, int(0.31 * w) : int(0.69 * w) : 2]
    if not band.size or np.count_nonzero(np.isfinite(band)) < 0.10 * band.size:
        return None
    mask = (band < 1.0).astype(np.uint8)
    if not mask.any():
        return float("inf")
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    candidates = np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= max(6, 0.018 * band.size)) + 1
    ranges = (float(np.percentile(band[labels == index], 10)) for index in candidates)
    return min(ranges, default=float("inf"))
