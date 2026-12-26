"""Deterministic planar integration. No ROS, camera, speech, or hardware imports."""

import argparse
from dataclasses import dataclass
from itertools import product
from math import cos, hypot, sin

from .config import load_config
from .controller import Controller
from .model import Pose, Sample, Vision
from .motion import project, wrap


@dataclass
class Plant:
    a: int
    b: int
    arrow: str
    lamp_at: float = 2.4
    pose: Pose = Pose(0.0, 0.0, 0.0)
    posture: str = "lie"
    speed: float = 0.0

    def sample(self, now, controller, confirm=True):
        step = controller.step
        tag = {"A": f"A{self.a}", "B": f"B{self.b}", "arrow": self.arrow}.get(step.name, "")
        origin = controller.origin or self.pose
        heading = (controller.reference or 0.0) + step.heading
        distance, _ = project(origin, self.pose, heading)
        lamp = self.lamp_at - distance + controller.config.front_offset
        vision = Vision(
            now,
            tag,
            offset=0.0,
            confidence=1.0,
            paired=True,
            depth_ok=True,
            light_range=lamp if 0 < lamp < 2.0 else None,
        )
        return Sample(
            self.pose,
            now,
            now,
            self.posture,
            vision=vision,
            confirmed=confirm,
            charging=step.kind == "charge",
            speed=self.speed,
        )

    def advance(self, cmd, dt):
        p = self.pose
        self.pose = Pose(
            p.x + dt * (cmd.forward * cos(p.yaw) - cmd.lateral * sin(p.yaw)),
            p.y + dt * (cmd.forward * sin(p.yaw) + cmd.lateral * cos(p.yaw)),
            wrap(p.yaw + cmd.yaw * dt),
        )
        self.posture = cmd.posture
        self.speed = hypot(cmd.forward, cmd.lateral)


def simulate(config, plant, dt=0.05):
    if not 0 < dt <= 0.25:
        raise ValueError("dt must be in (0, 0.25]")
    now = 0.0
    control = Controller(config, now)
    events = []
    last = None
    while not control.done:
        step = control.step
        if step is not last:
            events.append((now, step.kind, step.name))
            last = step
        command = control.tick(now, plant.sample(now, control))
        if command.speech:
            events.append((now, "speech", command.speech))
        plant.advance(command, dt)
        now += dt
    if control.error:
        raise RuntimeError(f"{control.step.name} at {now:.1f}s: {control.error}")
    return events


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config")
    parser.add_argument("--trace", action="store_true")
    args = parser.parse_args()
    config = load_config(args.config)
    for a, b, arrow in product((1, 2), (1, 2), ("left", "right")):
        plant = Plant(a, b, arrow)
        events = simulate(config, plant)
        print(f"A-{a} B-{b} {arrow:5} {events[-1][0]:.1f}s  {plant.pose}")
        if args.trace:
            for t, kind, name in events:
                print(f"{t:6.2f}  {kind:8}  {name}")


if __name__ == "__main__":
    main()
