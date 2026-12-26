"""Image operations independent of ROS. Positive steering turns left."""

import re

import cv2
import numpy as np

from .lane import estimate
from .model import Vision


def bay_label(text):
    match = re.fullmatch(r"([AB])\s*-?\s*([12])", text.strip().upper())
    return "".join(match.groups()) if match else ""


def read_bay(bgr, ocr=False):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    detector = cv2.QRCodeDetector()
    code, _, _ = detector.detectAndDecode(gray)
    if not code and gray.shape[1] >= 480:
        # A distant 20 cm card may have only two camera pixels per QR module.
        # Retry a bounded, centre-facing crop, keeping its actual quiet zone.
        h, w = gray.shape
        region = gray[: 3 * h // 4, w // 4 : -w // 4]
        for scale in (2, 3):
            if not region.size or max(region.shape) * scale > 1080:
                break
            enlarged = cv2.resize(region, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR)
            code, _, _ = detector.detectAndDecode(enlarged)
            if code:
                break
    if code or not ocr:
        return bay_label(code)
    import pytesseract

    return bay_label(
        pytesseract.image_to_string(
            gray, config="--psm 7 -c tessedit_char_whitelist=AB-12", timeout=1
        )
    )


def contours(mask):
    return cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]


def arrow(hsv, model):
    green = cv2.inRange(hsv, model.green_low, model.green_high)
    results = []
    for shape in contours(green):
        x, y, w, h = cv2.boundingRect(shape)
        if w * h < green.size * 0.003 or not 1.25 < w / h < 3.4:
            continue
        points = cv2.approxPolyDP(shape, 0.025 * cv2.arcLength(shape, True), True)
        if not 6 <= len(points) <= 9:
            continue
        # A horizontal bar has no triangular tip. Measure its outer column spans.
        roi = green[y : y + h, x : x + w] != 0
        spans = roi.sum(axis=0) / h
        n = max(1, w // 10)
        left, right = spans[:n].mean(), spans[-n:].mean()
        if min(left, right) < 0.29 and max(left, right) > 0.36 and abs(left - right) > 0.18:
            results.append("left" if left < right else "right")
    return results[0] if len(results) == 1 else ""


def lamp(mask, depth, model, *, project_lamp=None):
    # Depth must be registered to colour, never resized from a different viewpoint.
    if depth is None or mask.shape != depth.shape:
        return False, None
    h, w = mask.shape
    roi = depth[: int(0.85 * h), w // 5 : 4 * w // 5]
    if np.isfinite(roi).mean() < 0.10:
        return False, None
    ranges = []
    for shape in contours(mask):
        area = cv2.contourArea(shape)
        (x, y), r = cv2.minEnclosingCircle(shape)
        if not (0.012 * w < r < 0.30 * w and 0.18 * w < x < 0.82 * w and y < 0.85 * h):
            continue
        if area < 0.68 * np.pi * r * r:
            continue
        half = max(1, int(0.35 * r))
        centre = depth[max(0, int(y) - half) : int(y) + half, max(0, int(x) - half) : int(x) + half]
        good = centre[np.isfinite(centre)]
        if good.size < centre.size * 0.45:
            return False, None
        z = float(np.median(good))
        # Rulebook sphere diameter is 20 cm. Reject floor paint and small lamps
        # whose apparent angular size is incompatible with the aligned depth.
        diameter = 2 * r * (z + 0.10) / (model.fx * w)
        if 0.12 <= diameter <= 0.30:
            # Optional calibration for a pitched RGB-D sensor. Reject implausible
            # diameters in optical coordinates before converting to a forward gap.
            ranges.append(z if project_lamp is None else project_lamp(x, y, r, z))
    return True, min(ranges) if ranges else None


def observe(
    stage,
    bgr,
    stamp,
    model,
    depth=None,
    ocr=False,
    probe=None,
    *,
    lane_matches=None,
    project_lamp=None,
):
    if stage in ("A", "B"):
        return Vision(stamp, label=read_bay(bgr, ocr))
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    if stage == "arrow":
        return Vision(stamp, label=arrow(hsv, model))
    yellow = cv2.inRange(hsv, model.yellow_low, model.yellow_high)
    if stage == "curve":
        return estimate(yellow, stamp, probe, model, matches=lane_matches)
    if stage == "light":
        ok, distance = lamp(yellow, depth, model, project_lamp=project_lamp)
        return Vision(stamp, depth_ok=ok, light_range=distance)
    return Vision()
