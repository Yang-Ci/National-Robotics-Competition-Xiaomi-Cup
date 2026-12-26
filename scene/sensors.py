"""Synthetic camera inputs for the browser, using the same vision code as the robot."""

import base64
from dataclasses import replace
from math import cos, isfinite, sin

import cv2
import numpy as np

from cup.benchmark import Scene
from cup.lane import pixels
from cup.model import Pose
from cup.vision import observe

# A rerun may skip already computed camera projections while seeking to a
# checkpoint. Live frames always pass through OpenCV. No commands are cached.
_seek_cache = {}


def read_cards(encoded):
    if set(encoded) != {"A", "B", "arrow"}:
        raise ValueError("缺少场地标牌")
    cards = {}
    for key, data in encoded.items():
        raw = np.frombuffer(base64.b64decode(data, validate=True), dtype=np.uint8)
        card = cv2.imdecode(raw, cv2.IMREAD_COLOR)
        if (
            card is None
            or card.shape[0] != 400
            or card.shape[1] != (500 if key == "arrow" else 400)
        ):
            raise ValueError("场地标牌图像无效")
        cards[key] = card
    return cards


class Sensors:
    """Rectified sign crops, a projected lane and a registered synthetic RGB-D lamp."""

    def __init__(self, config, cards, origin):
        self.config = config
        self.cards = read_cards(cards)
        self.origin = origin
        self.scene = None
        self.image = None
        self.image_id = -1
        self.label = ""
        self.detail = ""
        self.last = None
        self.step = None
        self.last_tick = -100
        self.labels = {}
        self.lane = None

    def measure(self, session, sample):
        return replace(sample, vision=self.capture(session, sample))

    def capture(self, session, sample):
        control, tick = session.control, session.ticks
        step = control.step
        if step is not self.step:
            self.last = None
            self.step = step
        if step.kind not in ("scan", "curve", "light"):
            return sample.vision
        # Full control is 20 Hz. Supply time-stamped camera frames at 10 Hz.
        if self.last is not None and tick - self.last_tick < 2:
            return self.last
        model = self.config.camera
        depth = None
        key = None
        if step.kind == "scan":
            # Use the actual texture selected on the board. The controller only sees
            # decoded, timestamped labels. The scene choice itself is not a vote.
            card = self.cards[step.name]
            w = 300 if step.name == "arrow" else 240
            x = 10 + (tick % 3)
            image = np.full((260, w + 20, 3), 190, np.uint8)
            image[10:250, x : x + w] = cv2.resize(card, (w, 240), interpolation=cv2.INTER_AREA)
            name = step.name
        elif step.kind == "curve":
            if self.scene is None:
                self.scene = Scene(self.config)
            # Anchor the projection to the world track, independently of the
            # controller's current progress, estimated offset and travel direction.
            pose = sample.pose
            sensor = Pose(
                pose.x - self.config.track["exit"], pose.y - (self.origin - 6.5), pose.yaw
            )
            probe = control.probe
            sections = (
                None
                if probe is None
                else (
                    probe.expected_offset,
                    probe.sections.tobytes(),
                    probe.remaining,
                    np.asarray(probe.junction).tobytes(),
                )
            )
            key = (sensor, sections, self.config.camera, self.config.curve)
            if session.warming and key in _seek_cache:
                self.last_tick = tick
                self.last = replace(_seek_cache[key], stamp=session.now)
                return self.last
            image = self.scene.image(sensor)
            name = "curve"
        else:
            z = session.gap() + self.config.front_offset
            image = np.full((180, 240, 3), 32, np.uint8)
            depth = np.full((180, 240), 4.0, np.float32)
            if isfinite(z) and 0.15 < z < 2:
                radius = round(0.1 * 240 * model.fx / (z + 0.1))
                cv2.circle(image, (120, 62), radius, (0, 255, 255), -1)
                cv2.circle(depth, (120, 62), radius, z, -1)
            name = "light"
        matches = [] if name == "curve" and not session.warming else None
        result = observe(
            name, image, session.now, model, depth=depth, probe=control.probe, lane_matches=matches
        )
        self.lane = None
        if matches is not None:
            self.lane = (matches, sample.pose, control.probe, result, model)
        self.last_tick = tick
        if key is not None:
            if len(_seek_cache) >= 8192:
                _seek_cache.clear()
            _seek_cache[key] = result
        self.last = result
        self.image = image
        self.image_id = tick
        self.label = {
            "A": "A 区标牌",
            "B": "B 区标牌",
            "arrow": "路线箭头",
            "curve": "S 弯黄线",
            "light": "黄灯测距",
        }[name]
        if name == "curve":
            edge = "双侧" if result.paired else "单侧"
            self.detail = (
                f"{edge} · 修正 {result.offset * 100:+.1f} cm"
                if result.offset is not None
                else "等待黄线"
            )
        elif name == "light":
            self.detail = (
                "等待目标" if result.light_range is None else f"深度 {result.light_range:.2f} m"
            )
        else:
            self.detail = {"left": "左侧路线", "right": "右侧路线"}.get(
                result.label, result.label
            ) or "未识别"
            if result.label:
                self.labels[name] = result.label
        return result

    def lane_preview(self):
        """One set of inliers in sensor pixels and in the 3D arena, at exposure time."""
        matches, pose, probe, result, model = self.lane
        c, s = cos(pose.yaw), sin(pose.yaw)
        rows = []
        if matches:
            sections = probe.sections[[m[0] for m in matches]]
            # Missing edges are omitted after the vectorized projection.
            offsets = np.array([[0.0 if d is None else d for d in m[1:]] for m in matches])
            x, y, nx, ny = sections.T[:, :, None]
            forward, left = x + nx * offsets, y + ny * offsets
            h, w = self.image.shape[:2]
            u, v, _ = pixels(model, forward, left, w, h)
            wx = self.origin - pose.y - s * forward - c * left
            wz = self.config.track["exit"] - pose.x - c * forward + s * left
            points = np.stack((u, v, wx.round(5), wz.round(5)), axis=2).tolist()
            for stations, (index, *values) in zip(points, matches):
                rows.append(
                    [index, *[p if d is not None else None for d, p in zip(values, stations)]]
                )
        return {
            "rows": rows,
            "paired": bool(result.paired),
            "quality": round(result.confidence, 3),
            "offset": result.offset,
            "probes": 0 if probe is None else len(probe.sections),
        }

    def preview(self):
        if self.image is None:
            return None
        # Preserve every input pixel of the 320 x 240 lane image.
        image = self.image
        if self.lane is None:
            height = round(image.shape[0] * 168 / image.shape[1])
            image = cv2.resize(image, (168, height), interpolation=cv2.INTER_AREA)
        ok, png = cv2.imencode(".png", image)
        if not ok:
            return None
        lane = self.lane_preview() if self.lane is not None else None
        return [self.label, self.detail, base64.b64encode(png).decode("ascii"), self.image_id, lane]
