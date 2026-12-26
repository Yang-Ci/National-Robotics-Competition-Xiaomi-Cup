"""Export the same metric centreline used by the mission controller."""

import json
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "xiaomi_cup"))
import front  # noqa: E402

from cup.config import load_config  # noqa: E402
from cup.trajectory import smooth  # noqa: E402

config = load_config()
curve, _ = smooth(config.curve)
qr = cv2.QRCodeEncoder_create()
data = {
    "rgb": front.description(),
    "curve": curve.round(5).tolist(),
    "track": dict(config.track),
    "codes": {
        label: (qr.encode(label) == 0).astype(int).tolist()
        for label in ("A-1", "A-2", "B-1", "B-2")
    },
}
Path("src/map.json").write_text(json.dumps(data, separators=(",", ":")), encoding="utf8")
