"""Same controller on native MuJoCo or its official WebAssembly bindings."""

import sys
from math import cos, sin

import numpy as np

from .robot import LEGS

if sys.platform == "emscripten":
    from studio import bindings as mj

    def leg_kinematics(model, data):
        data.kinematics()
else:
    import mujoco as mj

    def leg_kinematics(model, data):
        mj.mj_kinematics(model, data)
        mj.mj_comPos(model, data)
        mj.mj_comVel(model, data)
        mj.mj_rne(model, data, 0, data.qfrc_bias)


class MotorPort:
    """Plant boundary. Expose an IMU/encoder packet and accept motor torques."""

    def __init__(self, model, data, start, pitch, joints, offset, noise=None):
        # This is the only root write. A fixture offset belongs to the
        # physical plant, never the alignment prior or a sensor packet.
        x, y, z, yaw = start
        lateral, da = offset
        x -= sin(yaw) * lateral
        y += cos(yaw) * lateral
        yaw += da
        cy, sy = cos(yaw / 2), sin(yaw / 2)
        cp, sp = cos(pitch / 2), sin(pitch / 2)
        data.qpos[:7] = (x, y, z, cy * cp, -sy * sp, cy * sp, sy * cp)
        data.qpos[7:] = joints
        mj.mj_forward(model, data)
        self._model, self._data = model, data
        self._noise = noise
        self._stamp = None

    def read(self):
        if self._stamp != self._data.time:
            raw = self._data.sensordata
            self._stamp = self._data.time
            self._imu = self._noise.joints(raw) if self._noise else raw.copy()
        return self._stamp, self._imu

    def actuate(self, torque, ticks):
        self._data.ctrl[:] = torque
        mj.mj_step(self._model, self._data, nstep=ticks)
        # mj_step leaves readings at the beginning of the last substep.
        mj.mj_forward(self._model, self._data)


def foot_loads(model, data):
    """Display and scoring only. No access from the servo loop."""
    pads = [model.geom(name + "_pad").id for name, *_ in LEGS]
    loads = [0.0] * 4
    force = np.empty(6)
    for j, ct in enumerate(data.contact):
        for g in ct.geom:
            if g in pads:
                mj.mj_contactForce(model, data, j, force)
                loads[pads.index(g)] += max(0.0, float(force[0]))
    return loads
