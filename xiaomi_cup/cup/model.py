"""Values exchanged at the boundaries of the control loop."""

from dataclasses import dataclass
from math import isfinite
from typing import TYPE_CHECKING, Optional

if TYPE_CHECKING:
    from .onboard import Reading


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def valid(self):
        return all(map(isfinite, (self.x, self.y, self.yaw)))


@dataclass(frozen=True)
class Vision:
    stamp: float = -1.0
    label: str = ""
    offset: Optional[float] = None
    confidence: float = 0.0
    paired: bool = False
    both_visible: bool = True
    depth_ok: bool = False
    light_range: Optional[float] = None
    tail_gap: Optional[float] = None
    junction: bool = False
    onboard: Optional["Reading"] = None


@dataclass(frozen=True)
class Sample:
    pose: Pose
    pose_time: float
    status_time: float
    posture: str = ""
    fault: str = ""
    vision: Vision = Vision()
    confirmed: bool = False
    speaking: bool = False
    charging: bool = False
    speed: float = 0.0
    walking: bool = True
    clearance: Optional[float] = float("inf")
    leveling: bool = False
    # Express this and clearance in the same frame (lens or body centre).
    standing_clearance: float = 0.25


@dataclass(frozen=True)
class Command:
    profile: str = "flat"
    forward: float = 0.0
    yaw: float = 0.0
    lateral: float = 0.0
    posture: str = ""
    speech: str = ""
    height: Optional[float] = None
    pitch: Optional[float] = None
    lift: Optional[float] = None
