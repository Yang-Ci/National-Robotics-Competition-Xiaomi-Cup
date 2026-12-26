"""Local, time-bounded competition inputs. No ROS or motion side effects."""

from dataclasses import dataclass
from threading import Lock


@dataclass(frozen=True)
class Power:
    connected: bool
    stamp: float
    since: float
    samples: int

    def fresh(self, now):
        return 0 <= now - self.stamp <= 2.5

    @property
    def stable(self):
        return self.samples >= 2 and self.stamp - self.since >= 0.12


class Inputs:
    def __init__(self):
        self.lock = Lock()
        self.power = None
        self.tap = -1.0

    def update_power(self, connected, stamp):
        with self.lock:
            old = self.power
            if old is not None and old.stamp >= stamp:
                return
            same = old is not None and old.connected == connected and old.fresh(stamp)
            self.power = Power(
                connected, stamp, old.since if same else stamp, old.samples + 1 if same else 1
            )

    def touch(self, stamp):
        with self.lock:
            if stamp > self.tap:
                self.tap = stamp

    def snapshot(self):
        with self.lock:
            return self.power, self.tap


class StartGate:
    """Arm on stable wired power, then require an observed disconnect after arming."""

    def __init__(self, now):
        self.start = now
        self.armed = False

    def check(self, now, power, ready):
        if now - self.start > 120.0:
            raise RuntimeError("等待充电状态或拔线超时")
        if not power or not power.fresh(now):
            self.armed = False
            return None
        if power.connected:
            self.armed = power.stable and ready
        elif self.armed:
            if not ready:
                raise RuntimeError("拔线时传感器未就绪")
            if power.stable:
                return power.since
        return None


def local_inputs(state, step, entered, now):
    power, tap = state.snapshot()
    if not power or not power.fresh(now):
        raise RuntimeError("电源状态超时")
    if power.connected and step.kind not in ("charge", "say"):
        raise RuntimeError("运行中检测到充电线")
    confirmed = step.kind == "wait" and entered < tap <= now and now - tap <= 0.5
    charging = power.connected and power.stable and power.since >= entered
    return confirmed, charging
