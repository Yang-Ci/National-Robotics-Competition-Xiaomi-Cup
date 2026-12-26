"""Offline floating-base MuJoCo model of the competition course."""

# Support both the installed ROS package and a clean checkout for desktop use.
import sys
from pathlib import Path

_checkout = Path(__file__).resolve().parents[2] / "xiaomi_cup"
if (_checkout / "cup").is_dir():
    sys.path.insert(0, str(_checkout))
