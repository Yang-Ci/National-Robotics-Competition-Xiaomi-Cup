"""Run the same renderer, control loop and floating-base physics without the UI."""

import argparse
import json
from dataclasses import asdict, replace
from itertools import product
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
from simulator import Problem

from cup.trajectory import smooth

from .runtime import CONFIG, DEFAULT, DT, World, blind_distance


def course_combinations():
    for a, b, arrow in product((1, 2), (1, 2), ("left", "right")):
        yield Problem(a, b, arrow, 1.0 if a == 1 else 3.4, 1.0 if b == 1 else 3.4)


def obstacle_trials():
    """Each legal slider position once per obstacle in each travel direction."""
    for arrow in ("left", "right"):
        for name in ("lamp", "rail"):
            outbound = (arrow == "right") == (name == "lamp")
            for tenths in range(10, 35):
                yield (
                    replace(DEFAULT, arrow=arrow, **{name: tenths / 10}),
                    (5 if outbound else 9),
                    True,
                )


def exercise(problem=DEFAULT, start=0, single=False, seek=False):
    """Measurements at controller ticks. Reference geometry never enters control."""
    began = monotonic()
    with World(problem, start, single, seek) as w:
        s, d, m = w.session, w.d, w.m
        track, _ = smooth(CONFIG.curve)
        line = np.column_stack((6.5 - track[:, 1], track[:, 0]))
        tray = m.geom("tray_envelope").id
        near = []
        phases = []
        counts = []
        mx = {}
        clearances = []
        gaps = []
        held = None
        dock_tilts = []
        no_support = 0
        visits = s.visits
        while not s.finished and w.stepcount <= 900 / DT:
            if not phases or s.phase != phases[-1]:
                phases.append(s.phase)
            step = s.control.step
            if step.kind == "dock":
                dock_tilts.append(float(np.degrees(np.arccos(np.clip(d.xmat[1, 8], -1, 1)))))
                no_support += int(not any(w.robot.walk.contacts))
            if step.kind == "curve":
                key = step.name
                dist = np.linalg.norm(line - d.qpos[:2], axis=1).min()
                mx[key] = max(mx.get(key, 0.0), float(dist))
                close = blind_distance(d, w.cam)
                if close is not None:
                    near.append(close)
            if step.kind == "light" and s.control.light.complete and counts and held is None:
                held = round(s.now - counts[0][1], 2)
            if step.kind == "light" and s.control.light.count:
                count = s.control.light.count
                if not counts or count != counts[-1][0]:
                    counts.append([int(count), round(s.now, 2)])
                gaps.extend(abs(d.site_xpos[w.robot.walk.toes[:2], 0] + 3 + problem.lamp))
            if abs(d.geom_xpos[tray, 0] + 3 + problem.rail) < 0.13 and d.qpos[1] < -0.5:
                top = d.geom_xpos[tray, 2] + np.abs(d.geom_xmat[tray, 6:9]) @ m.geom_size[tray]
                clearances.append(0.4 - float(top))
            w.advance()
        checks = {
            "finished": s.finished and not s.control.error,
            "no_collision": not w.robot.contacts,
            "finite": bool(np.isfinite(d.qpos).all() and np.isfinite(d.ctrl).all()),
            "clock": abs(d.time - 0.3 - w.stepcount * DT) < 0.0001,
        }
        if (5 if problem.arrow == "right" else 9) in phases:
            checks["lamp"] = bool(
                gaps
                and held is not None
                and held >= 5.0
                and min(gaps) >= 0.30
                and max(gaps) <= 0.70
                and [q[0] for q in counts] == [5, 4, 3, 2, 1]
                and all(b[1] - a[1] > 0.999 for a, b in zip(counts, counts[1:]))
            )
        if (5 if problem.arrow == "left" else 9) in phases:
            checks["bar"] = bool(clearances and min(clearances) > 0)
        if 2 in phases or 11 in phases:
            checks["camera"] = bool(
                mx and max(mx.values()) < 0.30 and sum(w.eyes.sightings[1:]) > 0
            )
        if 13 in phases:
            checks["dock"] = (
                s.control.step.name == "充电中"
                and w.robot.posture == "lie"
                and bool(np.linalg.norm(d.qpos[:2] - [6.655, -0.925]) < 0.03)
            )
        if start == 0 and not single:
            checks["all_stages"] = phases == list(range(14))
            checks["scan"] = w.eyes.labels == {
                "A": f"A{problem.a}",
                "B": f"B{problem.b}",
                "arrow": problem.arrow,
            }
            checks["service"] = s.visits == 4 and not s.loaded
        return {
            "problem": asdict(problem),
            "start": start,
            "passed": all(checks.values()),
            "checks": checks,
            "reason": s.control.error,
            "step": s.control.step.name,
            "phases": phases,
            "seconds": round(w.stepcount * DT, 2),
            "physics_steps": round(w.stepcount * DT / m.opt.timestep),
            "metres": round(w.odometer, 3),
            "scans": w.eyes.labels,
            "services": s.visits - visits,
            "contacts": sorted(w.robot.contacts),
            "max_lane_error_cm": {k: round(100 * v, 2) for k, v in mx.items()},
            "camera_near_cm": [round(100 * float(f(near)), 2) for f in [min, max]] if near else [],
            "lane_frames": dict(zip(("lost_or_exit", "single", "paired"), w.eyes.sightings)),
            "countdown": counts,
            "stop_seconds": held,
            "dock_tilt_deg": round(max(dock_tilts), 2) if dock_tilts else None,
            "dock_unsupported_samples": no_support if dock_tilts else None,
            "dock_error_cm": round(float(np.linalg.norm(d.qpos[:2] - [6.655, -0.925])) * 100, 2)
            if dock_tilts
            else None,
            "front_feet_at_stop_cm": [round(100 * float(f(gaps)), 2) for f in [min, max]]
            if gaps
            else [],
            "tray_margin_cm": round(100 * min(clearances), 2) if clearances else None,
            "runtime_s": round(monotonic() - began, 2),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--all", action="store_true", help="All eight A/B/direction combinations at travel limits"
    )
    parser.add_argument(
        "--stage", type=int, choices=range(1, 15), help="Run a single stage (1 to 14)"
    )
    parser.add_argument(
        "--obstacles",
        action="store_true",
        help="Run 100 single-stage tests over every lamp and bar setting",
    )
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.obstacles and (args.all or args.stage):
        parser.error("--obstacles runs its own set of problems and stages")
    cv2.setNumThreads(1)
    results = []
    problems = course_combinations() if args.all else (DEFAULT,)
    trials = (
        obstacle_trials()
        if args.obstacles
        else ((problem, (args.stage or 1) - 1, bool(args.stage)) for problem in problems)
    )
    for problem, start, single in trials:
        record = exercise(problem, start, single)
        results.append(record)
        print(json.dumps(record, ensure_ascii=False, allow_nan=False), flush=True)
        if args.output:
            args.output.write_text(
                json.dumps(results, ensure_ascii=False, indent=2), encoding="utf8"
            )
    return int(not all(r["passed"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
