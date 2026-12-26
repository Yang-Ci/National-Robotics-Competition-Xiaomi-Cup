"""Find the end of a painted corridor from a visible right-angle opening."""

from collections import deque

import cv2
import numpy as np

from .ground_vision import metres
from .ribbon import HALF_WIDTH, coordinates, unit


def corners(image):
    contours, _ = cv2.findContours(image.dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return
    pts = cv2.approxPolyDP(max(contours, key=cv2.contourArea), 3.0, True)[:, 0]
    if len(pts) < 3:
        return
    xy = metres(pts)
    for i, vertex in enumerate(xy):
        if not (0.54 < vertex[0] < 1.28 and abs(vertex[1]) < 0.65):
            continue
        for sign in (-1, 1):
            arm = xy[(i + sign) % len(xy)] - vertex
            approach = xy[(i - sign) % len(xy)] - vertex
            width = float(np.linalg.norm(arm))
            if width < 0.27 or np.linalg.norm(approach) < 0.085:
                continue
            outward = arm / width
            forward = -sign * np.array([outward[1], -outward[0]])
            if forward[0] < 0.19 or -unit(approach) @ forward < 0.93:
                continue
            # The transverse arm must be a measured yellow-to-road edge.
            e = image.edges
            delta = e[:, :2] - vertex
            along = delta @ outward
            ok = (
                (along > 0.04)
                & (along < width)
                & (np.abs(delta @ forward) < 0.025)
                & (e[:, 2:] @ forward > 0.94)
            )
            if ok.sum() < 6:
                continue
            yield vertex - HALF_WIDTH * outward, forward, width


class Opening:
    def __init__(self):
        self.votes = deque(maxlen=24)
        self.gate = None
        self.axis = None
        self.goal = None
        self.pads = deque(maxlen=12)
        self.bars = 0
        self.kind = ""
        self.last = None
        self.started = None

    @property
    def candidate(self):
        return len(self.votes) >= 4

    def update(self, loc, image, ref, now):
        if ref is None:
            return
        if self.goal is None:
            if self.votes and (
                now - self.votes[-1][0] > 3.2 or loc.distance - self.votes[-1][3] > 0.52
            ):
                self.votes.clear()
                self.pads.clear()
                self.bars = 0
            for p, t, _ in corners(image):
                s, d, v = coordinates(p[None], ref)
                if not (0.27 < s[0] < 1.29 and abs(d[0]) < 0.16 and v[0] @ t > 0.67):
                    continue
                centre = loc.world(p)
                axis = t @ loc.R.T
                if self.votes:
                    _, last, h, _ = self.votes[-1]
                    if np.linalg.norm(centre - last) > 0.081 or axis @ h < 0.96:
                        if self.candidate:
                            continue
                        self.votes.clear()
                self.votes.append((now, centre, axis, loc.distance))
                break
        if not self.candidate:
            return
        gate = np.median([a[1] for a in self.votes], axis=0)
        axis = unit(np.median([a[2] for a in self.votes], axis=0))
        lateral = np.array([-axis[1], axis[0]])
        # An inside elbow can look like a mouth. Require a second, disjoint
        # landmark: a painted apron or the opposite edge of a transverse road.
        e = image.edges
        delta = loc.world(e[:, :2]) - gate
        along = delta @ axis
        across = delta @ lateral
        straight = (
            ((e[:, 2:] @ loc.R.T) @ axis < -0.96)
            & (along > 2.4 * HALF_WIDTH)
            & (along < 1.55)
            & (abs(across) < 0.64)
        )
        if straight.sum() >= 14:
            band = straight & (abs(along - np.median(along[straight])) < 0.026)
            # The far edge must span both sides of the continuation.
            # A sharp inner corner shows a stripe to only one side and the
            # road beyond it is no wider than the lane already being followed.
            if band.sum() >= 14 and across[band].min() < -0.15 and across[band].max() > 0.15:
                self.bars += 1
                self.last = now
        if cv2.countNonZero(image.purple) > 1400 and self.kind != "junction":
            pixels = cv2.findNonZero(image.purple)[:, 0][::6]
            pts = loc.world(metres(pixels)) - gate
            along = pts @ axis
            across = pts @ lateral
            mid = along[(np.abs(across) < 0.16) & (along > 0.20)]
            if len(mid) > 80:
                gap = float(np.quantile(mid, 0.025))
                if 0.45 < gap < 1.5:
                    self.pads.append(gap)
                    self.last = now
        if len(self.pads) >= 3:
            self.kind = "apron"
            self.goal = gate + 0.5 * np.median(self.pads) * axis
        elif self.bars >= 3:
            self.kind = "junction"
            self.goal = gate
        if self.goal is not None:
            self.gate = gate
            self.axis = axis
            if self.started is None:
                self.started = loc.distance

    def anchors(self):
        if self.gate is None:
            return None
        length = 0.22 if self.goal is None else 0.30 + np.linalg.norm(self.goal - self.gate)
        return self.gate + np.arange(-0.12, length, 0.025)[:, None] * self.axis

    def remaining(self, loc):
        if self.goal is not None:
            return float((self.goal - loc.state[:2]) @ self.axis)
        return None
