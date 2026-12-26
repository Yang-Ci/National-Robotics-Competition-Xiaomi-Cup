"""Fit the course projection from measured ground points, without driving the robot."""

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class Fit:
    projection: dict
    rms_pixels: float
    inliers: int


def fit_camera(points, width, height, camera_x):
    """Points are [body x, body y, image u, image v]. Use robust weighted fits."""
    data = np.asarray(points, dtype=float)
    if data.ndim != 2 or data.shape[1] != 4 or len(data) < 6 or not np.all(np.isfinite(data)):
        raise ValueError("expected at least six finite x,y,u,v rows")
    x, y, u, v = data.T
    z = x - camera_x
    if not (
        np.all(z > 0.05) and np.all((u >= 0) & (u < width)) and np.all((v >= 0) & (v < height))
    ):
        raise ValueError("point behind camera or outside image")
    if not (min(y) < 0 < max(y) and np.ptp(x) > 0.2):
        raise ValueError("sample both sides of the centre line and multiple distances")
    horizontal = np.column_stack((np.ones(len(z)), -y / z))
    vertical = np.column_stack((np.ones(len(z)), 1.0 / z))
    weights = np.ones(len(data))

    def solve(matrix, values, weights):
        coefficients, _, rank, _ = np.linalg.lstsq(
            matrix * weights[:, None], values * weights, rcond=None
        )
        if rank < 2:
            raise ValueError("insufficient point spread")
        return coefficients

    for _ in range(10):
        cx, fx = solve(horizontal, u / width, weights)
        horizon, scale = solve(vertical, v / height, weights)
        residual = np.hypot(width * (cx - fx * y / z) - u, height * (horizon + scale / z) - v)
        weights = 1.0 / np.sqrt(1.0 + (residual / 3.0) ** 2)
    good = residual <= 6.0
    if good.sum() < max(6, 0.75 * len(data)) or not (fx > 0 and scale > 0):
        raise ValueError("poor fit, check ground coordinates and rectify the image")
    projection = {
        "fx": float(fx),
        "cx": float(cx),
        "horizon": float(horizon),
        "scale": float(scale),
        "camera_x": float(camera_x),
    }
    return Fit(projection, float(np.sqrt(np.mean(residual[good] ** 2))), int(good.sum()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", type=Path, help="CSV with header x,y,u,v")
    parser.add_argument("--width", required=True, type=int)
    parser.add_argument("--height", required=True, type=int)
    parser.add_argument("--camera-x", required=True, type=float)
    args = parser.parse_args()
    data = np.loadtxt(args.csv, delimiter=",", skiprows=1)
    fit = fit_camera(data, args.width, args.height, args.camera_x)
    print(f"# {fit.inliers}/{len(data)} inliers, RMS {fit.rms_pixels:.2f} pixels")
    print(yaml.safe_dump({"camera": fit.projection}, sort_keys=False))


if __name__ == "__main__":
    main()
