"""Single-writer, monotonic-time mission state machine."""

from .config import Config
from .light import LampStop
from .model import Command, Pose, Sample, Vision
from .motion import Drive, clamp, project, wrap
from .route import RIGHT, mission
from .safety import Watch
from .trajectory import Curve


class Controller:
    def __init__(self, config: Config, now: float, *, scan_from_lane=False):
        self.navigator_factory = None
        self.config = config
        self.drive = Drive(config)
        self.watch = Watch()
        self.plan = mission(config, scan_from_lane=scan_from_lane)
        self.step = next(self.plan)
        self.start = self.previous = self.entered = now
        self.done = False
        self.error = ""
        self.reference = None
        self.charger = None
        self._reset()

    @property
    def probe(self):
        return self.curve.probe if self.curve else None

    def _reset(self):
        self.navigator = None
        self.curve = None
        self.origin = None
        self.stable_since = None
        self.missing_since = None
        self.frame_time = -1.0
        self.candidate = ""
        self.votes = 0
        self.spoken = False
        self.light = LampStop(self.config) if self.step.kind == "light" else None

    def abort(self, reason):
        if not self.done:
            self.error = reason
            self.done = True
        return self.drive.stop()

    def _advance(self, value=None):
        try:
            self.step = self.plan.send(value)
            self.entered = self.previous
            self._reset()
        except StopIteration:
            self.done = True
        return self.drive.stop()

    def _steady(self, condition, seconds=0.16):
        if not condition:
            self.stable_since = None
        elif self.stable_since is None:
            self.stable_since = self.previous
        return self.stable_since is not None and self.previous - self.stable_since >= seconds

    def _lost(self, reason):
        if self.missing_since is None:
            self.missing_since = self.previous
        if self.previous - self.missing_since > 1.2:
            return self.abort(reason)
        return self.drive.stop()

    def tick(self, now: float, s: Sample) -> Command:
        """Advance by one sensor snapshot, never waiting for another callback."""
        if self.done:
            return self.drive.stop()
        dt, elapsed = now - self.previous, now - self.entered
        self.previous = now
        step = self.step
        if not 0 <= dt <= 0.25:
            return self.abort("控制周期异常")
        if now - self.start >= 900 or elapsed > step.timeout:
            return self.abort("超时 " + step.name)
        if step.kind == "curve" and self.navigator_factory is not None:
            return self._onboard(now, dt, s)
        problem = self.watch.check(now, s, self.drive.last)
        if problem:
            return self.abort(problem)
        if step.kind == "curve" or (step.kind in ("walk", "light") and step.distance > 0):
            # A forward-facing camera cannot cover reverse travel. Latch obstacles
            # so reduced speed after braking cannot automatically re-enable motion.
            if s.clearance is None:
                return self._lost("前向深度无效")
            speed = max(s.speed, self.drive.last.forward)
            stop = (
                max(0.25, s.standing_clearance, self.config.front_offset + 0.10)
                + 0.30 * speed
                + speed**2 / (2 * self.config.motion.acceleration)
            )
            if not s.clearance > stop:
                return self.abort("前方净空不足")
            if step.kind == "walk" or (self.light and self.light.complete):
                self.missing_since = None
        if self.reference is None:
            self.reference = s.pose.yaw
            self.charger = s.pose
        if self.origin is None:
            self.origin = s.pose

        if step.kind in ("stand", "lie", "wait", "charge", "say"):
            return self._stationary(s, elapsed)
        if step.kind == "scan":
            return self._scan(s.vision, now)

        fresh = self.entered < s.vision.stamp <= now and now - s.vision.stamp <= 0.30
        if step.kind == "curve":
            return self._follow(dt, s, fresh)
        heading = self.reference + step.heading
        error = wrap(heading - s.pose.yaw)
        if step.kind == "turn":
            if self._steady(abs(error) < 0.018):
                return self._advance()
            return self.drive.move("flat", dt, self.config.motion.heading_gain * error)

        if step.kind == "dock":
            return self._dock(dt, s, error)
        if step.kind in ("walk", "light"):
            return self._straight(dt, s, heading, error, fresh)
        return self.abort("未知动作 " + step.kind)

    def _stationary(self, s: Sample, elapsed: float) -> Command:
        step = self.step
        if step.kind in ("stand", "lie"):
            # Require fresh, sustained acknowledgement and minimum settling time.
            minimum = 5.0 if step.kind == "lie" else 2.0
            if (
                self._steady(s.status_time > self.entered and s.posture == step.kind, 0.35)
                and elapsed >= minimum
            ):
                return self._advance()
            return self.drive.posture(step.kind)
        if step.kind in ("wait", "charge"):
            if s.posture != "lie":
                return self.abort("等待期间趴下反馈丢失")
            ready = s.charging if step.kind == "charge" else s.confirmed
            return self._advance() if ready else self.drive.stop()
        if not self.spoken and not s.speaking:
            self.spoken = True
            return self.drive.stop(step.name)
        if self.spoken and not s.speaking:
            return self._advance()
        return self.drive.stop()

    def _scan(self, v: Vision, now: float) -> Command:
        step = self.step
        max_age = 0.85
        fresh = self.entered < v.stamp <= now and now - v.stamp <= max_age
        if fresh and v.stamp > self.frame_time:
            options = (
                ("left", "right") if step.name == "arrow" else (step.name + "1", step.name + "2")
            )
            consecutive = self.candidate == v.label and 0 < v.stamp - self.frame_time <= max_age
            self.votes = self.votes + 1 if consecutive else 1
            self.candidate, self.frame_time = v.label, v.stamp
            if self.votes >= 3 and v.label in options:
                return self._advance(v.label)
        return self.drive.stop()

    def _dock(self, dt: float, s: Sample, error: float) -> Command:
        x, y = project(s.pose, self.charger, s.pose.yaw)
        if abs(y) > 0.28 or abs(error) > 0.35 or x < self.step.distance - 0.35 or x > 0.15:
            return self.abort("桩位偏差过大")
        settled = abs(x) < 0.015 and abs(y) < 0.015 and abs(error) < 0.025 and abs(s.speed) < 0.035
        if self._steady(settled, 0.25):
            return self._advance()
        # Align sideways at the mouth of the station before reversing.
        return self.drive.move(
            "bay",
            dt,
            self.config.motion.heading_gain * error,
            x if abs(y) < 0.08 else 0.0,
            lateral=1.35 * y,
        )

    def _straight(self, dt: float, s: Sample, heading: float, error: float, fresh: bool) -> Command:
        step = self.step
        along, lateral = project(self.origin, s.pose, heading)
        remaining = step.distance - along
        sign = 1 if step.distance > 0 else -1

        if abs(lateral) > 0.25 or abs(error) > 0.65:
            return self.abort("偏离路线 " + step.name)
        yaw = self.config.motion.heading_gain * error - sign * clamp(
            self.config.motion.lateral_gain * lateral, 0.35
        )
        if self.light and self.light.complete and s.leveling:
            return self.drive.stop()
        if self.light and not self.light.complete:
            try:
                remaining, speech, missing = self.light.step(
                    self.previous, s, fresh, along, remaining
                )
            except ValueError as exc:
                return self.abort(str(exc))
            if missing:
                return self._lost(missing)
            self.missing_since = None
            if not remaining:
                return self.drive.stop(speech)
        if sign * remaining <= 0.018:
            return self._advance()
        return self.drive.move(step.profile, dt, yaw, remaining)

    def _onboard(self, now, dt, s):
        # Sensor mode never queries Curve, its probe, a global origin or pose.
        if self.navigator is None:
            self.navigator = self.navigator_factory()
            self.watch = Watch()
        reading = s.vision.onboard
        if reading is None:
            return self.abort("缺少巡线传感器数据")
        t = reading.travel
        local = Sample(
            Pose(t.x, t.y, t.yaw), t.stamp, s.status_time, fault=s.fault, walking=s.walking
        )
        problem = self.watch.check(now, local, self.drive.last)
        if problem:
            return self.abort(problem)
        pilot = self.navigator
        self.drive.last = pilot.step(now, dt, reading)
        if pilot.error:
            return self.abort(pilot.error)
        if pilot.done:
            self.watch = Watch()
            return self._advance()
        return self.drive.last

    def _follow(self, dt: float, s: Sample, fresh: bool) -> Command:
        if self.curve is None:
            self.curve = Curve(self.config, self.origin, self.reference, self.step.heading == RIGHT)
        path = self.curve
        path.locate(s.pose)
        if path.cross_track > 0.40:
            return self.abort("超出弯道定位范围")
        if path.remaining <= 0.035:
            return self._advance()
        v = s.vision
        # The last camera footprint extends beyond the lane. Use the last accepted
        # correction only inside this short, bounded exit and keep requiring RGB.
        if not fresh:
            return self._lost("弯道图像超时")
        visible = path.incorporate(v)
        exit_zone = path.exit_observed(self.previous)
        path.in_blind_zone = not visible and exit_zone
        if not visible and not exit_zone:
            return self._lost("丢失黄线")
        if v.both_visible and not v.paired and not exit_zone:
            last = path.last_pair if path.last_pair is not None else self.entered
            if self.previous - last > 2.0:
                return self._lost("双边黄线持续缺失")
        self.missing_since = None
        try:
            curvature = path.pursuit()
        except ValueError as exc:
            return self.abort(str(exc))
        scale = path.speed_scale(v) if visible else 0.70
        return self.drive.move("curve", dt, 0.0, path.remaining, curvature=curvature, scale=scale)
