"""Adversarial input check. Run separately, outside the live server."""

import json
from dataclasses import replace
from unittest.mock import patch

import cv2
import numpy as np

from cup import controller
from cup.model import Pose
from cup.onboard import Navigator
from cup.rig import REFERENCE

from . import paint, validate
from .runtime import Dynamics, World


def forbidden(*args, **kwargs):
    raise AssertionError("The pilot requested a planned curve, global pose or terrain query")


def exercise(start, *, clipped=False):
    """Alter only the printed paint and judge, leave the configured route untouched."""
    if start not in (2, 11):
        raise ValueError("Choose an S bend")
    centre = paint.centreline("standard").copy()
    shift = 0.19 * np.sin(np.pi * centre[:, 1] / 4.5) ** 2
    # The 3.6 m carpet can accommodate an inward shift of the tightest
    # hairpin. Reversing it removes the outside stripe for a long stretch,
    # providing a separate negative control for the lost-line stop.
    centre[:, 0] += (-1 if clipped else 1) * shift
    outside = float(np.abs(centre[:, 0]).max()) + 0.4
    if (outside > 1.8) != clipped:
        raise AssertionError("Unexpected extent of the test paint")

    def warped(_layout):
        return centre

    reference = Navigator(REFERENCE)
    ticks = 0

    class CheckedWorld(World):
        def advance(self, confirm=False):
            super().advance(confirm)
            # Isolate the actual stripe traversal. The following stationary
            # alignment turn is part of the mission after leaving the paint.
            if reference.done:
                self.session.paused_at_boundary = True

        def __enter__(self):
            super().__enter__()
            self.robot.walk.terrain = forbidden
            control = self.session.control
            original = control._onboard

            def checked(now, dt, sample):
                nonlocal ticks
                expected = reference.step(now, dt, sample.vision.onboard)
                bad = Pose(float("nan"), 123.0, -456.0)
                actual = original(now, dt, replace(sample, pose=bad))
                ticks += 1
                if reference.done:
                    if control.step.kind == "curve" or any(
                        (actual.forward, actual.lateral, actual.yaw)
                    ):
                        raise AssertionError("Stage transition disagrees with the isolated pilot")
                elif actual != expected:
                    raise AssertionError(f"Sensor replay disagrees at tick {ticks}")
                return actual

            control._onboard = checked
            return self

    # Avoid reusing a cached texture before or after the experimental run.
    paint.track.cache_clear()
    try:
        with (
            patch.object(paint, "centreline", warped),
            patch.object(validate, "centreline", warped),
            patch.object(validate, "World", CheckedWorld),
            patch.object(controller, "Curve", forbidden),
            patch.object(Dynamics, "pose", property(forbidden)),
            patch.object(Dynamics, "clearance", forbidden),
        ):
            result = validate.exercise(start=start, single=True, seek=True)
    finally:
        paint.track.cache_clear()
    result["layout"] = "clipped" if clipped else "warped"
    result["max_paint_shift_cm"] = round(float(shift.max()) * 100, 2)
    result["replayed_ticks"] = ticks
    result["checks"]["isolated"] = ticks > 0 and ticks == round(result["seconds"] / validate.DT)
    result["passed"] = all(result["checks"].values()) and reference.done
    if clipped:
        result["expected_stop"] = bool(
            reference.error == result["reason"] == "丢失可用黄线"
            and not reference.done
            and 0 < reference.loc.distance < result["course_length_m"]
            and all(result["checks"][k] for k in ("isolated", "finite", "no_collision", "clock"))
        )
    return result


def main():
    cv2.setNumThreads(1)
    traversals = [exercise(stage) for stage in (2, 11)]
    stops = [exercise(stage, clipped=True) for stage in (2, 11)]
    print(
        json.dumps(
            {"traversals": traversals, "line_loss": stops},
            ensure_ascii=False,
            indent=2,
            allow_nan=False,
        )
    )
    ok = all(r["passed"] for r in traversals) and all(r["expected_stop"] for r in stops)
    return int(not ok)


if __name__ == "__main__":
    raise SystemExit(main())
