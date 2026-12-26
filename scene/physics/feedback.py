"""Physical sensor adapter and a separate kinematic copy for the leg servo."""

from math import cos, sin

import mujoco as mj

from cup.inertial import LegIMU

from .robot import FOOT, HIP, LOWER, OFFSET, SHOULDER, TOE_X, UPPER


class Feedback:
    """Reads only the sensor bus. No root state, scene queries or contact data."""

    def __init__(self, model, noise=None):
        self.noise = noise
        self.model = model
        self.local = mj.MjData(model)
        self.legs = LegIMU(HIP, SHOULDER, OFFSET, UPPER, LOWER, TOE_X, FOOT)
        self.stamp = None

    def read(self, stamp, readings):
        if self.stamp == stamp:
            return self.local
        if self.noise is not None:
            readings = self.noise.joints(readings)
        rate, accel, q, dq = readings[:3], readings[3:6], readings[6:18], readings[18:30]
        est = self.legs
        est.update(stamp, rate, accel, q, dq)
        self.stamp = stamp
        d, m = self.local, self.model
        # Build the kinematic model from encoders and relative IMU attitude.
        # No contacts or dynamics of the simulated field are solved on this copy.
        cr, sr = cos(est.roll / 2), sin(est.roll / 2)
        cp, sp = cos(est.pitch / 2), sin(est.pitch / 2)
        cy, sy = cos(est.yaw / 2), sin(est.yaw / 2)
        d.qpos[:7] = (
            est.x,
            est.y,
            est.height,
            cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            cy * sp * cr + sy * cp * sr,
            sy * cp * cr - cy * sp * sr,
        )
        d.qpos[7:] = q
        d.qvel[:3] = (est.vx, est.vy, 0.0)
        d.qvel[3:6] = rate
        d.qvel[6:] = dq
        mj.mj_kinematics(m, d)
        mj.mj_comPos(m, d)
        mj.mj_comVel(m, d)
        mj.mj_rne(m, d, 0, d.qfrc_bias)
        return d
