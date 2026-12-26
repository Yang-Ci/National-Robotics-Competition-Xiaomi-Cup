"""Draw the surveyed track once in world coordinates. No controller state."""

from functools import lru_cache

import cv2
import numpy as np
from simulator import CONFIG, ORIGIN

from cup.trajectory import smooth

from .assets import png

# OpenCV BGR, metres with +X to the right of the plan, +Y towards the top.
P = 280
ROAD = (51, 43, 35)
STRIPE = (6, 188, 252)
WHITE = (243, 246, 248)


@lru_cache(maxsize=1)
def track():
    img = np.empty((round(3.6 * P), round(19.6 * P), 3), np.uint8)
    img[:] = (204, 209, 210)

    def uv(x, y):
        return round((9.8 + x) * P), round((1.8 - y) * P)

    def rect(a, b, c, d, col, line=-1):
        cv2.rectangle(img, uv(a, b), uv(c, d), col, line, cv2.LINE_AA)

    def word(s, x, y, font, col, weight):
        (w, h), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_DUPLEX, font, weight)
        a, b = uv(x, y)
        cv2.putText(
            img,
            s,
            (a - w // 2, b + h // 2),
            cv2.FONT_HERSHEY_DUPLEX,
            font,
            col,
            weight,
            cv2.LINE_AA,
        )

    points, _ = smooth(CONFIG.curve)
    line = np.array([uv(6.5 - y, x) for x, y in points] + [uv(1.85, -0.17)], np.int32)
    for col, margin, thick in [(STRIPE, 0.15, 0.80), (ROAD, 0, 0.60)]:

        def part(x, z, w, b, margin=margin, col=col):
            rect(x - margin, -z + margin, x + w + margin, -z - b - margin, col)

        for z in (-1.5, 0.5):
            part(-8.5, z, 10.5, 1)
            part(-9.5, z, 1.0, 1.0)
        for x in (1, -8.5):
            part(x, -1.5, 1, 3)
        part(7.23, -1.5, 2.27, 3)
        part(6.23, -0.5, 1.16, 2)
        cv2.polylines(img, [line], False, col, round(thick * P), cv2.LINE_AA)
    for x, y, label in [
        (7.73, 1.0375, "A-1"),
        (7.73, -1.0375, "A-2"),
        (-9, -1, "B-1"),
        (-9, 1, "B-2"),
    ]:
        h = 0.4625 if x > 0 else 0.5
        rect(x - 0.5, y - h, x + 0.5, y + h, (89, 133, 14))
        rect(x - 0.45, y - h + 0.05, x + 0.45, y + h - 0.05, (171, 220, 135), 2)
        for i in (-1, 1):
            for j in (-1, 1):
                u = x + i * 0.45
                v = y + j * (h - 0.05)
                cv2.line(img, uv(u, v), uv(u - 0.084 * i, v), WHITE, 5)
                cv2.line(img, uv(u, v), uv(u, v - 0.084 * j), WHITE, 5)
        word(label, x, y + 0.041, 2.45, WHITE, 5)
        word("D E L I V E R Y", x, y - 0.135, 0.49, (207, 238, 198), 1)
    rect(6.23, -0.5, 7.08, -1.5, (190, 77, 118))
    word("D O C K", ORIGIN, -1.3, 0.68, WHITE, 2)
    cv2.arrowedLine(
        img, uv(ORIGIN, -1.09), uv(ORIGIN, -0.675), WHITE, 14, cv2.LINE_AA, tipLength=0.37
    )
    return png(img)


def board(label):
    image = np.full((400, 500 if label in ("left", "right") else 400, 3), 255, np.uint8)
    if label in ("left", "right"):
        vertices = np.int32(
            [[46, 200], [155, 80], [155, 140], [454, 140], [454, 260], [155, 260], [155, 320]]
        )
        cv2.fillPoly(image, [vertices], (16, 214, 0))
        if label == "right":
            image = cv2.flip(image, 1)
    else:
        qr = cv2.QRCodeEncoder_create().encode(label)
        size = 380 // len(qr)
        code = np.repeat(np.repeat(qr, size, 0), size, 1)
        i = (400 - len(code)) // 2
        image[i : i + len(code), i : i + len(code)] = code[:, :, None]
    return image


def banner():
    img = np.full((180, 1740, 3), (60, 43, 25), np.uint8)
    bold = cv2.FONT_HERSHEY_DUPLEX
    cv2.rectangle(img, (57, 39), (67, 139), (43, 105, 255), -1)
    cv2.putText(img, "XIAOMI CUP", (99, 113), bold, 2.15, WHITE, 4, cv2.LINE_AA)
    cv2.putText(img, "2025   /   ROBOTICS", (590, 108), bold, 1.1, (205, 184, 158), 2, cv2.LINE_AA)
    cv2.putText(img, "01", (1502, 129), bold, 3.4, (101, 162, 255), 6, cv2.LINE_AA)
    for i in range(9):
        x = 1100 + i * 34
        cv2.line(img, (x, 165), (x + 70, 12), (99, 74, 41), 8, cv2.LINE_AA)
    return png(img)


def badge():
    img = np.full((108, 324, 3), (236, 243, 249), np.uint8)
    font = cv2.FONT_HERSHEY_DUPLEX
    cv2.rectangle(img, (13, 14), (22, 94), (32, 103, 255), -1)
    cv2.putText(img, "XIAOMI CUP", (41, 53), font, 1.24, (48, 34, 27), 3, cv2.LINE_AA)
    cv2.putText(img, "CYBERDOG  2   /   CARGO", (44, 85), font, 0.56, (84, 64, 52), 1, cv2.LINE_AA)
    return png(img)
