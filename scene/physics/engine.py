"""Same controller on native MuJoCo or its official WebAssembly bindings."""

import sys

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
