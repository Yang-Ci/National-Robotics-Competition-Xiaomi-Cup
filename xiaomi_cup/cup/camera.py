"""Latest-only camera pipeline. Frame stamps use the controller clock."""

from threading import Lock

from .model import Vision
from .vision import observe


class Camera:
    def __init__(self, model, ocr=False):
        self.lock = Lock()
        self.ocr = ocr
        self.model = model
        self.probe = None
        self.stage = ""
        self.depth = None
        self.depth_stamp = -1.0
        self.vision = Vision()
        self.epoch = 0
        self.raw = (None, None, None)

    def select(self, step, probe=None, *, onboard=False):
        stage = "onboard" if onboard else (step.name if step.kind == "scan" else step.kind)
        with self.lock:
            self.probe = probe
            if stage != self.stage:
                self.stage = stage
                self.epoch += 1
                self.vision = Vision()
                self.raw = (None, None, None)
            return self.raw if onboard else self.vision

    def update_depth(self, stamp, depth):
        with self.lock:
            if stamp > self.depth_stamp:
                self.depth_stamp, self.depth = stamp, depth

    def update_image(self, stamp, decode):
        with self.lock:
            stage, epoch, probe = self.stage, self.epoch, self.probe
            if (
                stage not in ("A", "B", "arrow", "curve", "light", "onboard")
                or stamp <= self.vision.stamp
            ):
                return
            depth = self.depth if abs(self.depth_stamp - stamp) <= 0.08 else None
        if stage == "onboard":
            image = decode()
            with self.lock:
                if self.epoch == epoch and stamp > self.vision.stamp:
                    self.vision = Vision(stamp)
                    self.raw = (stamp, image, depth)
            return
        value = observe(stage, decode(), stamp, self.model, depth, self.ocr, probe)
        with self.lock:
            if self.epoch == epoch and stamp > self.vision.stamp:
                self.vision = value
