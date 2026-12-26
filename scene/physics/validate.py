"""Run the same renderer, control loop and floating-base physics without the UI."""

import argparse
import gc
import json
from dataclasses import asdict, replace
from itertools import product
from math import sin
from pathlib import Path
from time import monotonic

import cv2
import numpy as np
from simulator import Problem

from cup.motion import wrap

from .drive import yaw_of
from .engine import foot_loads
from .paint import LAYOUTS, centreline
from .runtime import DEFAULT, DT, Dynamics, World, blind_distance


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


def exercise(
    problem=DEFAULT,
    start=0,
    single=False,
    seek=False,
    layout="standard",
    noise_seed=None,
    spawn_error=(0.0, 0.0),
    audit=False,
):
    """Measurements at controller ticks. Reference geometry never enters control."""
    # Each previous camera callback holds a reference to its World. Python's
    # collection thresholds miss the much larger native model and GPU buffers.
    # Release unreachable sessions before allocating the next trial in a batch.
    gc.collect()
    began = monotonic()
    world_type = World
    if audit:
        from .audit import AuditedWorld

        world_type = AuditedWorld
    with world_type(
        problem, start, single, seek, layout=layout, noise_seed=noise_seed, spawn_error=spawn_error
    ) as w:
        s, d, m = w.session, w.d, w.m
        track = centreline(layout)
        line = np.column_stack((6.5 - track[:, 1], track[:, 0]))
        tray = m.geom("tray_envelope").id
        near = []
        phases = []
        local_errors = []
        intervals = []
        bays = []
        last_service = None
        counts = []
        mx = {}
        errors = {}
        endpoints = {}
        coverage = {}
        visits_sensor = 0
        clearances = []
        gaps = []
        held = None
        dock_tilts = []
        no_support = 0
        visits = s.visits
        while not s.finished and w.stepcount <= 900 / DT:
            if not phases or s.phase != phases[-1]:
                phases.append(s.phase)
                intervals.append(
                    {
                        "stage": s.phase + 1,
                        "name": s.stages[s.phase],
                        "start": round(w.stepcount * DT, 2),
                    }
                )
            # Only the referee joins the two streams. Never write to the estimator.
            estimate = w.robot.walk.location(s.now)
            local_errors.append(
                (
                    np.hypot(estimate.x - d.qpos[0], estimate.y - d.qpos[1]),
                    abs(wrap(estimate.yaw - yaw_of(d))),
                )
            )
            step = s.control.step
            if step.kind == "wait" and last_service is not step:
                last_service = step
                bay = step.name.split()[1]
                east, north = {
                    "A-1": (7.73, 1.0375),
                    "A-2": (7.73, -1.0375),
                    "B-1": (-9.0, -1.0),
                    "B-2": (-9.0, 1.0),
                }[bay]
                # Check the actual four pads at the handoff, independently of
                # the control state machine's odometry or acknowledgement.
                xy = d.site_xpos[w.robot.walk.toes, :2]
                edges = [0.5, 0.4625 if bay.startswith("A") else 0.5]
                margin = float(np.min(edges - np.abs(xy - [east, north])))
                bays.append(
                    {
                        "bay": bay,
                        "pad_margin_cm": round(margin * 100, 2),
                        "lying": bool(w.robot.posture == "lie" and d.qpos[2] < 0.145),
                    }
                )
            if step.kind == "dock":
                dock_tilts.append(float(np.degrees(np.arccos(np.clip(d.xmat[1, 8], -1, 1)))))
                no_support += int(not any(foot_loads(w.m, w.d)))
            if step.kind == "curve":
                key = step.name
                distances = np.linalg.norm(line - d.qpos[:2], axis=1)
                i = int(distances.argmin())
                dist = distances[i]
                coverage.setdefault(key, set()).add(i)
                errors.setdefault(key, []).append(float(dist))
                reverse = step.heading < 0
                endpoints[key] = float(distances[0 if reverse else -1])
                visits_sensor += int(s.control.navigator is not None)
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
                # Preserve the sign so stopping past the signal cannot score.
                gaps.extend(
                    (d.site_xpos[w.robot.walk.toes[:2], 0] + 3 + problem.lamp) * sin(step.heading)
                )
            if abs(d.geom_xpos[tray, 0] + 3 + problem.rail) < 0.13 and d.qpos[1] < -0.5:
                top = d.geom_xpos[tray, 2] + np.abs(d.geom_xmat[tray, 6:9]) @ m.geom_size[tray]
                clearances.append(0.4 - float(top))
            w.advance()
        positions, angles = np.array(local_errors).T
        for record, end in zip(intervals, [r["start"] for r in intervals[1:]] + [w.stepcount * DT]):
            record["end"] = round(end, 2)
            segment = positions[round(record["start"] / DT) : round(end / DT)]
            record["position_rms_cm"] = round(float(np.sqrt(np.mean(segment**2))) * 100, 2)
            record["position_max_cm"] = round(float(segment.max()) * 100, 2)
        checks = {
            "finished": s.finished and not s.control.error,
            "no_collision": not w.contacts,
            "finite": bool(np.isfinite(d.qpos).all() and np.isfinite(d.ctrl).all()),
            "clock": abs(d.time - (Dynamics.SETTLE_TICKS + w.stepcount) * DT) < 0.0001,
        }
        if bays:
            checks["handoff"] = all(b["pad_margin_cm"] > 1.9 and b["lying"] for b in bays)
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
                mx
                and max(mx.values()) < 0.15
                and sum(w.eyes.sightings[1:]) > 0
                and visits_sensor > 0
                and all(nav.done and nav.loc.updates > 0 for nav in w.eyes.pilots)
                and max(endpoints.values()) < 0.09
                and all(len(cells) / len(line) > 0.82 for cells in coverage.values())
            )
        if 13 in phases:
            checks["dock"] = (
                s.control.step.name == "充电中"
                and w.robot.posture == "lie"
                and bool(d.qpos[2] < 0.145)
                and bool(np.linalg.norm(d.qpos[:2] - [6.655, -0.925]) < 0.03)
            )
        if start == 0 and not single:
            checks["all_stages"] = phases == list(range(14))
            checks["scan"] = w.eyes.labels == {
                "A": f"A{problem.a}",
                "B": f"B{problem.b}",
                "arrow": problem.arrow,
            }
            checks["service"] = (
                s.visits == 4
                and not s.loaded
                and [b["bay"] for b in bays]
                == [f"A-{problem.a}", f"B-{problem.b}", f"B-{3 - problem.b}", f"A-{3 - problem.a}"]
            )
            checks["survey"] = all(
                k in w.eyes.survey.counts for k in ("north", "east", "grade", "stones")
            )
        replay = w.replay_stats() if audit else None
        if replay:
            checks["sensor_replay"] = (
                replay["command_ticks"] == w.stepcount
                and replay["motor_updates_with_settle"] > w.stepcount
                and replay["physics_steps_with_settle"] == round(d.time / m.opt.timestep)
                and replay["rgbd_frames"] > 0
            )
        return {
            "sensor_replay": replay,
            "problem": asdict(problem),
            "layout": layout,
            "noise_seed": noise_seed,
            "spawn_error_m_rad": list(spawn_error),
            "course_length_m": round(float(np.linalg.norm(np.diff(line, axis=0), axis=1).sum()), 3),
            "navigators": [
                {
                    "vision_updates": nav.loc.updates,
                    "paired_recoveries": nav.path.reacquired,
                    "exit": nav.exit.kind,
                    "gate_votes": len(nav.exit.votes),
                    "odometer_m": round(nav.loc.distance, 3),
                    "completed": nav.done,
                }
                for nav in w.eyes.pilots
            ],
            "start": start,
            "passed": all(checks.values()),
            "checks": checks,
            "reason": s.control.error,
            "step": s.control.step.name,
            "phases": phases,
            "segments": intervals,
            "bays": bays,
            "localization": {
                "updates": w.eyes.survey.counts,
                "rms_cm": round(float(np.mean(positions**2) ** 0.5) * 100, 2),
                "p95_cm": round(float(np.percentile(positions, 95)) * 100, 2),
                "max_cm": round(float(positions.max()) * 100, 2),
                "heading_rms_deg": round(float(np.degrees(np.mean(angles**2) ** 0.5)), 2),
            },
            "seconds": round(w.stepcount * DT, 2),
            "physics_steps": round(w.stepcount * DT / m.opt.timestep),
            "metres": round(w.odometer, 3),
            "scans": w.eyes.labels,
            "services": s.visits - visits,
            "contacts": sorted(w.contacts),
            "end_miss_cm": {k: round(100 * v, 2) for k, v in endpoints.items()},
            "coverage_pct": {k: round(100 * len(v) / len(line), 2) for k, v in coverage.items()},
            "rms_lane_error_cm": {
                k: round(100 * float(np.mean(np.square(v)) ** 0.5), 2) for k, v in errors.items()
            },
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
    parser.add_argument("--a", type=int, choices=(1, 2))
    parser.add_argument("--b", type=int, choices=(1, 2))
    parser.add_argument("--arrow", choices=("left", "right"))
    parser.add_argument(
        "--lamp", type=float, help="Lamp location in the practice zone, 1.0 to 3.4 m"
    )
    parser.add_argument(
        "--rail", type=float, help="Bar location in the practice zone, 1.0 to 3.4 m"
    )
    parser.add_argument(
        "--audit",
        action="store_true",
        help="Replay all sensor packets into a second controller without a plant",
    )
    parser.add_argument("--layout", choices=LAYOUTS, default="standard")
    parser.add_argument(
        "--noise", type=int, help="Seed for IMU, encoders, RGB and depth throughout the run"
    )
    parser.add_argument("--seek", action="store_true", help="Start directly at the lane")
    parser.add_argument("--lateral", type=float, default=0.0, help="Practice entry error in m")
    parser.add_argument("--yaw", type=float, default=0.0, help="Practice heading error in rad")
    args = parser.parse_args()
    if args.audit and (args.stage or args.obstacles):
        parser.error("--audit requires a complete mission")
    if args.seek and (args.stage not in (3, 12) or args.all or args.obstacles):
        parser.error("--seek requires a single S bend (--stage 3 or 12)")
    if not (-0.12 <= args.lateral <= 0.12 and -0.25 <= args.yaw <= 0.25):
        parser.error("Spawn offset exceeds 0.12 m or 0.25 rad")
    if args.obstacles and (args.all or args.stage):
        parser.error("--obstacles runs its own set of problems and stages")
    cv2.setNumThreads(1)
    results = []
    overrides = {k: val for k in asdict(DEFAULT) if (val := getattr(args, k)) is not None}
    if overrides and (args.all or args.obstacles):
        parser.error("Choose either a single recipe or a test matrix")
    if args.noise is not None and args.noise < 0:
        parser.error("--noise requires a nonnegative seed")
    try:
        selected = replace(DEFAULT, **overrides)
    except ValueError as exc:
        parser.error(str(exc))
    problems = course_combinations() if args.all else (selected,)
    trials = (
        obstacle_trials()
        if args.obstacles
        else ((problem, (args.stage or 1) - 1, bool(args.stage)) for problem in problems)
    )
    for problem, start, single in trials:
        record = exercise(
            problem,
            start,
            single,
            seek=args.seek,
            layout=args.layout,
            noise_seed=args.noise,
            spawn_error=(args.lateral, args.yaw),
            audit=args.audit,
        )
        results.append(record)
        print(json.dumps(record, ensure_ascii=False, allow_nan=False), flush=True)
        if args.output:
            args.output.write_text(
                json.dumps(results, ensure_ascii=False, indent=2), encoding="utf8"
            )
    return int(not all(r["passed"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
