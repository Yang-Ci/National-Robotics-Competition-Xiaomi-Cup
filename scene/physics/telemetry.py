"""Read-only diagnostic layers built solely from the navigator's observations."""

import numpy as np

from cup.ground_vision import project
from cup.local_filter import rotation
from cup.ribbon import HALF_WIDTH, parameterize


def visible(uv, size):
    return np.all((uv >= 0) & (uv < size), axis=1)


def lane_view(pilot):
    obs, fit, loc = pilot.image, pilot.path, pilot.loc
    accepted = fit.accepted
    edges = obs.edges[accepted]
    points = edges[:, :2]
    centres = points + HALF_WIDTH * edges[:, 2:]
    size = pilot.optics.size
    # Account for the control tick between exposures without using a camera
    # transform from the renderer. The overlay belongs to the captured frame.
    frame = pilot.frame_pose
    R = rotation(frame[2])
    current = loc.body(points @ R.T + frame[:2])
    rows = []
    middle = []
    curve = []
    if len(points):
        uv = project(points, obs.H)
        direction = edges[:, 3]
        for i, p in enumerate(uv):
            if not (0 <= p[0] < size[0] and 0 <= p[1] < size[1]):
                continue
            row = [i, None, None, None]
            row[1 if direction[i] < 0 else 3] = p.round(1).tolist()
            rows.append(row)
    if fit.trace is not None:
        ref = loc.body(fit.trace)
        s, _ = parameterize(ref)
        mask = (s > -0.16) & (s < fit.end + 0.025)
        curve = ref[mask][::2].round(3).tolist()
        xy = (fit.trace[mask] - frame[:2]) @ R
        uv = project(xy, obs.H)
        middle = uv[visible(uv, size)].round(1).tolist()
    gate = None
    if pilot.exit.gate is not None:
        gate = loc.body(pilot.exit.gate).round(3).tolist()
    return {
        "rows": rows,
        "middle": middle,
        "probes": len(obs.edges),
        "paired": fit.paired,
        "blind": pilot.exit.gate is not None,
        "exit": pilot.exit.kind,
        "remaining": pilot.exit.remaining(loc),
        "crossTrack": abs(pilot.offset),
        "offset": pilot.offset,
        "local": curve,
        "measured": current.round(3).tolist(),
        "centres": loc.body(centres @ R.T + frame[:2]).round(3).tolist(),
        "prediction": pilot.mpc.plan.round(3).tolist(),
        "distance": round(loc.distance, 3),
        "matches": loc.matches,
        "updates": loc.updates,
        "supports": loc.last.supports,
        "gate": gate,
        "reason": pilot.reason,
        "bend": round(pilot.mpc.bend, 2),
    }
