"""Validate an entire course before connecting to the motion board."""

from dataclasses import dataclass
from math import hypot, isfinite
from pathlib import Path
from types import MappingProxyType
from typing import Mapping, Optional, Tuple

import yaml


@dataclass(frozen=True)
class Profile:
    gait: int
    speed: float
    yaw_rate: float
    height: float
    lift: float
    pitch: float


@dataclass(frozen=True)
class CameraModel:
    fx: float
    cx: float
    horizon: float
    scale: float
    camera_x: float
    yellow_low: tuple
    yellow_high: tuple
    green_low: tuple
    green_high: tuple
    ground_matrix: tuple = ()


@dataclass(frozen=True)
class Tuning:
    acceleration: float
    angular_acceleration: float
    heading_gain: float
    lateral_gain: float
    lookahead: float
    stop_gap: float
    terrain_margin: float


@dataclass(frozen=True)
class Config:
    track: Mapping[str, float]
    profiles: Mapping[str, Profile]
    front_offset: float
    stand: Tuple[int, int]
    lie: Tuple[int, int]
    commissioned: bool
    loaded_height: Optional[float]
    camera: CameraModel
    motion: Tuning
    curve: Tuple[Tuple[float, float], ...]

    def require_hardware(self):
        if not self.commissioned or self.loaded_height is None:
            raise ValueError("实机运行须先完成标定并测量载货高度")
        if self.loaded_height > 0.38:
            raise ValueError("限高杆下需预留至少 2 cm 净空")


def _range(name, value, lo, hi):
    if type(value) not in (int, float) or not isfinite(value) or not lo <= value <= hi:
        raise ValueError(f"{name} must be in [{lo}, {hi}]")


def _shape(config, default, name="config"):
    if isinstance(default, dict):
        if not isinstance(config, dict) or set(config) != set(default):
            raise ValueError(f"unexpected or missing keys in {name}")
        for key, value in default.items():
            _shape(config[key], value, key)


def load_config(path=None):
    def read(p):
        return yaml.safe_load(Path(p).read_text(encoding="utf8"))

    default = read(Path(__file__).with_name("course.yaml"))
    c = read(path) if path else default
    _shape(c, default)
    for name, value in c["track"].items():
        _range(name, value, 0.10, 10.0)
    profiles = {}
    for key, fields in c["profiles"].items():
        p = Profile(**fields)
        if type(p.gait) is not int or p.gait not in (6, 9, 10, 20, 21, 22, 23, 24, 25, 26, 27):
            raise ValueError(f"{key} unknown gait")
        for attr, low, high in (
            ("speed", 0.04, 0.6),
            ("yaw_rate", 0.1, 1.5),
            ("height", 0.12, 0.35),
            ("lift", 0.01, 0.15),
            ("pitch", -0.35, 0.35),
        ):
            _range(key + "." + attr, getattr(p, attr), low, high)
        profiles[key] = p
    for key in ("stand", "lie"):
        pair = c[key]
        if (
            not isinstance(pair, list)
            or len(pair) != 2
            or any(type(x) is not int or not 0 <= x <= 127 for x in pair)
        ):
            raise ValueError("invalid posture mapping")
    if c["lie"] == c["stand"] or type(c["commissioned"]) is not bool:
        raise ValueError("invalid deployment configuration")
    if c["loaded_height"] is not None:
        _range("loaded_height", c["loaded_height"], 0.15, 1.0)
    _range("front_offset", c["front_offset"], -0.4, 0.4)
    for key, lo, hi in (
        ("fx", 0.1, 2.0),
        ("cx", 0.25, 0.75),
        ("horizon", -0.5, 0.8),
        ("scale", 0.01, 1.0),
        ("camera_x", -0.2, 0.4),
    ):
        _range(key, c["camera"][key], lo, hi)
    for color in ("yellow", "green"):
        low, high = [c["camera"][color + suffix] for suffix in ("_low", "_high")]
        if len(low) != 3 or len(high) != 3 or any(type(v) is not int for v in low + high):
            raise ValueError(color + " HSV")
        for i, limit in enumerate((179, 255, 255)):
            _range(color, low[i], 0, limit)
            _range(color, high[i], low[i], limit)
        c["camera"][color + "_low"] = tuple(low)
        c["camera"][color + "_high"] = tuple(high)
    for key, lo, hi in (
        ("acceleration", 0.1, 1.0),
        ("angular_acceleration", 0.3, 5.0),
        ("heading_gain", 0.2, 5.0),
        ("lateral_gain", 0.2, 5.0),
        ("lookahead", 0.25, 0.65),
        ("stop_gap", 0.39, 0.60),
        ("terrain_margin", 0.0, 0.4),
    ):
        _range(key, c["motion"][key], lo, hi)
    if c["motion"]["terrain_margin"] >= c["track"]["approach"]:
        raise ValueError("terrain margin exceeds available run-up")
    curve = tuple(tuple(pt) for pt in c["curve"])
    if len(curve) < 4 or curve[0] != (0, 0):
        raise ValueError("curve must start at the local origin")
    for x, y in curve:
        _range("curve x", x, -3, 3)
        _range("curve y", y, -1, 7)
    for (x, y), (u, v) in zip(curve, curve[1:]):
        _range("curve spacing", hypot(x - u, y - v), 0.03, 1.0)
    if abs(curve[-1][0]) >= c["track"]["junction"]:
        raise ValueError("curve exit is outside junction")
    return Config(
        MappingProxyType(c["track"]),
        MappingProxyType(profiles),
        c["front_offset"],
        tuple(c["stand"]),
        tuple(c["lie"]),
        c["commissioned"],
        c["loaded_height"],
        CameraModel(**c["camera"]),
        Tuning(**c["motion"]),
        curve,
    )
