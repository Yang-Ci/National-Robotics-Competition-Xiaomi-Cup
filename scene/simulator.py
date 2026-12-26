"""Offline browser adapter. The controller and the course are the ROS package's own files."""

import json
from dataclasses import dataclass, replace
from math import hypot, isfinite, pi, sin

import front
from sensors import Sensors

from cup.config import load_config
from cup.controller import Controller
from cup.motion import project
from cup.route import mission
from cup.safety import Watch
from cup.sim import Plant

DT = 0.05
FRONT_FOOT = 0.164
BASE = load_config()
# Simulation-only shoulder height for the model with its 23.6 cm removable bin.
# Do not infer a physical low-gait command or a safe clearance from this preview.
CONFIG = replace(
    BASE,
    camera=front.camera(BASE.camera, BASE.profiles["curve"].height, 0.0),
    profiles={
        **BASE.profiles,
        "crawl": replace(BASE.profiles["crawl"], height=0.136),
        "curve": replace(BASE.profiles["curve"], pitch=0.0),
    },
)
ORIGIN = 6.5 + CONFIG.track["aisle_to_curve"] - CONFIG.track["charger_to_bays"]


@dataclass(frozen=True)
class Problem:
    a: int
    b: int
    arrow: str
    lamp: float
    rail: float

    def __post_init__(self):
        if self.a not in (1, 2) or self.b not in (1, 2) or self.arrow not in ("left", "right"):
            raise ValueError("未知库位或方向")
        if not all(isfinite(v) and 1.0 <= v <= 3.4 for v in (self.lamp, self.rail)):
            raise ValueError("障碍位置超出练习范围")


def chapters(problem):
    """Index semantic checkpoints against this recipe, without integrating any poses."""
    first, other = ("石板", "限高杆"), ("坡道", "黄灯")
    if problem.arrow == "right":
        first, other = other, first
    stages = [
        ("离桩起身", "离桩出发"),
        ("A", f"A-{problem.a} 取货"),
        ("进入 S 弯", "去程 S 弯"),
        ("arrow", "识别路口箭头"),
        (first[0], "去程 · " + first[0]),
        (first[1], "去程 · " + first[1]),
        ("B", f"B-{problem.b} 卸货"),
        ("前往 B 区配货位", f"B-{3 - problem.b} 取货"),
        ("B 区引道", "返程选道"),
        (other[1], "返程 · " + other[1]),
        (other[0], "返程 · " + other[0]),
        ("返回弯道入口", "返程 S 弯"),
        ("返回 A 区", f"A-{3 - problem.a} 卸货"),
        ("对准充电站", "倒车返桩"),
    ]
    tags = {"A": f"A{problem.a}", "B": f"B{problem.b}", "arrow": problem.arrow}
    route = mission(CONFIG, scan_from_lane=True)
    marks = []
    item = next(route)
    i = 0
    while True:
        if len(marks) < len(stages) and stages[len(marks)][0] == item.name:
            marks.append(i)
        i += 1
        try:
            item = route.send(tags[item.name] if item.kind == "scan" else None)
        except StopIteration:
            break
    if len(marks) != len(stages):
        raise ValueError("赛题阶段与控制器路线不一致")
    return [label for _, label in stages], marks + [i]


class Session:
    def __init__(
        self, problem, cards, start=0, single=False, manual=False, seek_curve=False, warm_lane=None
    ):
        self.problem = problem
        self.sensors = Sensors(CONFIG, cards, ORIGIN)
        self.stages, self.marks = chapters(problem)
        if type(start) is not int or not 0 <= start < len(self.stages):
            raise ValueError("无效的任务阶段")
        self.robot = Plant(problem.a, problem.b, problem.arrow)
        self.control = Controller(CONFIG, 0.0, scan_from_lane=True)
        self.ticks = self.phase = self.index = self.visits = 0
        self.distance = self.speech_until = 0.0
        self.speech = ""
        self.down = 1.0
        self.loaded = False
        self.warming = True
        self.last_image = -100
        self.single = False
        self.manual = False
        self.paused_at_boundary = False
        # Warm the same generator, filters, integrators and safety timers. No teleporting
        # into a fresh controller with an empty cargo or an incorrect return branch.
        while self.phase < start and not self.control.done:
            if warm_lane is not None and self.control.step.kind == "curve":
                # Practice reset only. Skip an earlier completed chapter's
                # lane without ever running the legacy planar lane algorithm.
                self.robot.pose = warm_lane(self.phase)
                self.control.watch = Watch()
                self.control._advance()
                self.index += 1
                self.ticks += 1
            else:
                self.tick()
        if self.control.done:
            raise ValueError(self.control.error or "未抵达所选阶段")
        if seek_curve:
            if start not in (2, 11):
                raise ValueError("巡线机位只支持去程或返程 S 弯")
            while (
                self.phase == start and self.control.step.kind != "curve" and not self.control.done
            ):
                self.tick()
            if self.control.done or self.phase != start:
                raise ValueError(self.control.error or "未抵达 S 弯")
        self.warming = False
        self.single = single
        self.manual = manual
        self.start_tick = self.ticks
        self.start_distance = self.distance

    @property
    def now(self):
        return self.ticks * DT

    @property
    def waiting(self):
        return (
            self.manual and self.control.step.kind in ("wait", "charge") and not self.control.done
        )

    @property
    def finished(self):
        return self.control.done or self.paused_at_boundary

    def gap(self):
        # Straight section. Measure from the front paw to the fixed world-space lamp.
        x = ORIGIN - self.robot.pose.y
        lamp_x = -3.0 - self.problem.lamp
        return (x - lamp_x) * sin(self.control.step.heading) - FRONT_FOOT

    def tick(self, confirm=False):
        if self.finished or (self.waiting and not confirm):
            return
        ctl = self.control
        step, now = ctl.step, self.now
        accepted = confirm if self.manual else now - ctl.entered >= 1.6
        sample = self.robot.sample(now, ctl, confirm=accepted)
        sample = replace(
            sample, speaking=now < self.speech_until, charging=step.kind == "charge" and accepted
        )
        sample = replace(sample, vision=self.sensors.capture(self, sample))
        cmd = ctl.tick(now, sample)
        if cmd.speech:
            self.speech = cmd.speech
            self.speech_until = now + (0.72 if self.speech.isdecimal() else 1.45)
        if step is not ctl.step:
            self.index += 1
            if step.kind == "wait":
                self.visits += 1
                self.loaded = step.name.endswith("取货")
            if self.index == self.marks[self.phase + 1]:
                self.phase += 1
                if self.single:
                    self.paused_at_boundary = True
        if cmd.posture == "lie":
            self.down = min(1.0, self.down + DT / 1.85)
        elif cmd.posture == "stand":
            self.down = max(0.0, self.down - DT / 1.35)
        self.distance += hypot(cmd.forward, cmd.lateral) * DT
        self.robot.advance(cmd, DT)
        self.ticks += 1

    def fraction(self):
        c = self.control
        step = c.step
        if c.done and not c.error:
            return 1.0
        sub = 0.0
        if step.kind == "curve" and c.curve:
            sub = c.curve.index / (len(c.curve.xy) - 1)
        elif step.kind in ("walk", "light") and c.origin:
            along, _ = project(c.origin, self.robot.pose, step.heading)
            sub = along / step.distance
        elif step.kind in ("lie", "stand", "wait"):
            sub = (self.now - c.entered) / {"stand": 2, "lie": 5, "wait": 1.6}[step.kind]
        start, end = self.marks[self.phase : self.phase + 2]
        return (self.index - start + min(0.999, max(0, sub))) / (end - start)

    def state(self):
        c, p = self.control, self.robot.pose
        cmd = c.drive.last
        step = c.step
        snapshot = None
        image_id = self.sensors.image_id
        if (
            self.ticks - image_id < 8
            and image_id > self.last_image
            and (step.kind in ("scan", "curve") or image_id - self.last_image >= 5)
        ):
            snapshot = self.sensors.preview()
            self.last_image = image_id
        return {
            "observation": snapshot,
            "tick": self.ticks,
            "recognized": dict(self.sensors.labels),
            "elapsed": round((self.ticks - self.start_tick) * DT, 2),
            "x": ORIGIN - p.y,
            "z": CONFIG.track["exit"] - p.x,
            "yaw": pi / 2 + p.yaw,
            "phase": self.phase,
            "progress": self.fraction(),
            "kind": step.kind,
            "name": step.name,
            "profile": cmd.profile,
            "gait": CONFIG.profiles[cmd.profile].gait,
            "forward": cmd.forward,
            "lateral": cmd.lateral,
            "turn": cmd.yaw,
            "line_offset": float(c.curve.offset) if step.kind == "curve" and c.curve else None,
            "height": cmd.height if cmd.height is not None else 0.27,
            "pitch": cmd.pitch or 0,
            "lift": cmd.lift or 0.035,
            "down": self.down,
            "speech": self.speech if self.now < self.speech_until else "",
            "countdown": c.light.count if c.light else None,
            "gap": self.gap() if step.kind == "light" and self.gap() >= 0 else None,
            "loaded": self.loaded,
            "visits": self.visits,
            "distance": round(self.distance - self.start_distance, 3),
            "waiting": self.waiting and not self.finished,
            "done": c.done,
            "boundary": self.paused_at_boundary,
            "error": c.error,
        }

    def advance(self, n, confirm=False):
        if type(n) is not int or not 1 <= n <= 128:
            raise ValueError("无效的仿真步数")
        frames = []
        for i in range(n):
            self.tick(confirm and i == 0)
            frames.append(self.state())
            if self.waiting or self.finished:
                break
        return frames


session = None


def handle(raw):
    """Single-writer message interface used by the dedicated Web Worker."""
    global session
    request = json.loads(raw)
    if request["type"] == "new":
        session = Session(
            Problem(**request["problem"]),
            request["cards"],
            request["start"],
            request["single"],
            request["manual"],
            request.get("seekCurve", False),
        )
        response = {"stages": session.stages, "frame": session.state()}
    elif request["type"] == "advance" and session:
        response = {"frames": session.advance(request["steps"], request.get("confirm", False))}
    elif request["type"] == "continue" and session and session.paused_at_boundary:
        session.paused_at_boundary = False
        session.single = False
        response = {"frame": session.state()}
    else:
        raise ValueError("无效的仿真请求")
    return json.dumps(response, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
