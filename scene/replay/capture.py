"""Record one uninterrupted mission. The recorder observes the controller, never drives it."""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import cv2
import mujoco
import numpy as np
from physics.runtime import DEFAULT, DT, EXPOSURE_TICKS, World, blind_distance
from physics.telemetry import lane_view


def marks(pilot):
    """Keep only the image-space overlays. No ground truth is sent to the pilot."""
    info = lane_view(pilot)
    samples = [row[1] or row[3] for row in info["rows"]]
    edges = [[round(x), round(y)] for x, y in samples]
    middle = [[round(x), round(y)] for x, y in info["middle"]]
    return {"edges": edges, "middle": middle, "paired": info["paired"]}


def capture(folder):
    folder.mkdir(parents=True, exist_ok=True)
    images = folder / "rgb"
    images.mkdir(exist_ok=True)
    cv2.setNumThreads(1)
    phases, poses, records, images_meta = [], [], [], {}
    with World(DEFAULT, start=0, single=False, seek=False) as w:
        s = w.session
        previous, last_frame = None, -2
        while not s.finished:
            tick, step, phase = w.stepcount, s.control.step, s.phase
            if not phases or phase != phases[-1]["index"]:
                phases.append({"index": phase, "name": s.stages[phase], "first": tick})
                print(f"{tick * DT:7.2f}  {phase + 1:02}  {s.stages[phase]}", flush=True)
            poses.append(w.d.qpos.copy())
            height = w.d.xmat[1].reshape(3, 3)
            pitch = np.arcsin(np.clip(-height[2, 0], -1, 1))
            estimate = w.robot.walk.location(s.now)
            row = {
                "estimate": [round(float(estimate.x), 4), round(float(estimate.y), 4)],
                "error_cm": round(
                    100 * float(np.hypot(estimate.x - w.d.qpos[0], estimate.y - w.d.qpos[1])), 2
                ),
                "phase": phase,
                "kind": step.kind,
                "name": step.name,
                "loaded": s.loaded,
                "pitch": round(float(np.degrees(pitch)), 1),
                "distance": round(w.odometer, 3),
                "speed": round(float(w.robot.speed), 3),
                "count": s.control.light.count if s.control.light else None,
                "speech": s.speech if s.now < s.speech_until else "",
            }
            # All driving and recognition stages reuse the sensor exposure.
            # The stationary actions get observer-only views from the same lens.
            sensing = step.kind in EXPOSURE_TICKS
            fresh = step is not previous or tick - last_frame >= 2
            rgb = w.render_sensor() if fresh and not sensing else None
            near = blind_distance(w.d, w.cam) if step.kind == "curve" else None
            w.advance()
            if sensing:
                fresh = w.eyes.image_id == tick
                if fresh:
                    rgb = w.eyes.image
            if fresh:
                last_frame = tick
                ok = cv2.imwrite(
                    str(images / f"{tick:05}.png"), rgb, [cv2.IMWRITE_PNG_COMPRESSION, 1]
                )
                if not ok:
                    raise OSError("Cannot save the RGB exposure")
                if step.kind == "curve":
                    pilot = w.eyes.pilots[-1]
                    data = marks(pilot)
                    data["near"] = round(near * 100, 1) if near is not None else None
                    data["offset"] = round(100 * pilot.offset, 1)
                    images_meta[tick] = data
            row["frame"] = last_frame
            row["sensing"] = sensing
            row["landmarks"] = list(w.eyes.survey.last) if sensing and step.kind != "curve" else []
            row["services"] = s.visits
            row["lamp_gap"] = w.eyes.range_gap if step.kind == "light" else None
            records.append(row)
            previous = step
        if s.control.error or w.contacts or s.control.step.name != "充电中":
            raise RuntimeError((s.control.error, s.control.step.name, w.contacts))
        if [p["index"] for p in phases] != list(range(14)) or s.visits != 4:
            raise RuntimeError("Incomplete mission")
        if len(w.eyes.pilots) != 2 or not all(p.done for p in w.eyes.pilots):
            raise RuntimeError("Incomplete line following")
        metadata = {
            "problem": asdict(DEFAULT),
            "mujoco": mujoco.__version__,
            "fps": round(1 / DT),
            "frames": w.stepcount,
            "steps": round(w.stepcount * DT / w.m.opt.timestep),
            "distance": round(w.odometer, 3),
            "result": s.control.step.name,
            "recognized": w.eyes.labels,
            "phases": phases,
            "rows": records,
            "vision": images_meta,
        }
    np.save(folder / "positions.npy", np.stack(poses), allow_pickle=False)
    (folder / "take.json").write_text(
        json.dumps(metadata, ensure_ascii=False, allow_nan=False, separators=(",", ":")),
        encoding="utf8",
    )
    print("Finished", len(records), "frames", metadata["distance"], "m", metadata["recognized"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    capture(parser.parse_args().folder)
