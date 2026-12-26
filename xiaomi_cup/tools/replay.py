"""Write a self-contained route viewer. Run python -m tools.replay from xiaomi_cup."""

import argparse
import json
from itertools import product
from pathlib import Path

from cup.config import load_config
from cup.controller import Controller
from cup.sim import Plant


def record(config, plant):
    machine = Controller(config, 0.0)
    steps = []
    frames = []
    last = None
    for tick in range(18001):
        now = tick * 0.05
        step = machine.step
        changed = last is not step
        if changed:
            steps.append([len(frames), step.kind, step.name])
            last = step
        cmd = machine.tick(now, plant.sample(now, machine))
        if changed or cmd.speech or tick % 5 == 0 or machine.done:
            p = plant.pose
            frames.append(
                [
                    round(now, 2),
                    round(p.x, 3),
                    round(p.y, 3),
                    round(p.yaw, 3),
                    len(steps) - 1,
                    cmd.profile,
                    round(cmd.forward, 3),
                    cmd.speech,
                ]
            )
        if machine.done:
            if machine.error:
                raise RuntimeError(machine.error)
            break
        plant.advance(cmd, 0.05)
    return {"steps": steps, "frames": frames}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=Path("routes.html"))
    args = parser.parse_args()
    config = load_config()
    data = {
        f"{a}{b}{arrow}": record(config, Plant(a, b, arrow))
        for a, b, arrow in product((1, 2), (1, 2), ("left", "right"))
    }
    tpl = Path(__file__).with_suffix(".html").read_text(encoding="utf8")
    args.output.write_text(
        tpl.replace("/*DATA*/", json.dumps(data, separators=(",", ":"))), encoding="utf8"
    )


if __name__ == "__main__":
    main()
