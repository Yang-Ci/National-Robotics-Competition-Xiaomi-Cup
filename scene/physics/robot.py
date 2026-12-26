"""MJCF source for the CyberDog 2. Body axes are forward, left, up.

Mass properties, gear ratios, axle spacing and joint ranges come from
MiRoboticsLab/cyberdog_simulator at da63839. Contact shapes are proxies.
The cargo tray, servo gains and contact coefficients are simulation choices.
"""

import xml.etree.ElementTree as ET
from math import radians

import numpy as np
from front import CX, CY, FX, FY, HEIGHT, POSITION, ROTATION, WIDTH

LEGS = (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1))
HIP = 0.164
SHOULDER = 0.042
OFFSET = 0.094
UPPER = 0.12
TOE_X = 0.0055
LOWER = 0.18341 - 0.019 / 2
FOOT = 0.019
LIMIT = 1.5484 * 7.75
DT = 0.002
BIN_BASE = 0.094
BIN_TOP = 0.236


def value(x):
    if isinstance(x, str):
        return x
    if np.isscalar(x):
        return format(float(x), ".10g")
    return " ".join(value(s) for s in x)


def tag(parent, kind, **attributes):
    return ET.SubElement(parent, kind, {k: value(v) for k, v in attributes.items()})


def inertia(parent, mass, com, tensor):
    tag(parent, "inertial", mass=mass, pos=com, fullinertia=tensor)


def rigid(body, name, kind, pos, size, **attrs):
    # 1 = terrain, 2 = robot. Suppress contacts between adjacent motor housings.
    return tag(
        body,
        "geom",
        name=name,
        type=kind,
        pos=pos,
        size=size,
        group=3,
        contype=2,
        conaffinity=1,
        rgba=(0, 0, 0, 0),
        **attrs,
    )


def decorative(body, shape, colour, **attrs):
    return tag(
        body, "geom", type=shape, rgba=colour, contype=0, conaffinity=0, group=2, mass=0, **attrs
    )


def rotor(parent, name, xyz):
    # Rotor mounts are rigid. Reflected joint inertia is in
    # the armature term, separate from the rotor's translational mass.
    fixed = tag(parent, "body", name=name, pos=xyz)
    inertia(fixed, 0.0567, (0, 0, 0), (0.0000253, 0.0000478, 0.0000253, 0, 0, 0))


def joint(parent, motors, name, axis, limits):
    tag(
        parent,
        "joint",
        name=name,
        type="hinge",
        axis=axis,
        range=tuple(radians(d) for d in limits),
        damping=0.01,
        frictionloss=0.10,
        armature=(0.0000253 if axis[0] else 0.0000478) * 7.75**2,
    )
    tag(
        motors,
        "motor",
        name=name + "_motor",
        joint=name,
        gear=1,
        ctrllimited="true",
        ctrlrange=(-LIMIT, LIMIT),
    )


def add_leg(root, motors, key, f, s, visual):
    a = tag(root, "body", name=key + "_abad", pos=(f * HIP, s * SHOULDER, 0))
    joint(a, motors, key + "_abad_joint", (1, 0, 0), (-39, 39))
    inertia(
        a,
        0.354,
        (-0.00392 * f, 0.015 * s, -0.000306),
        (0.000190, 0.000276, 0.000233, -0.000027 * s * f, -0.000000344 * f, 0.00000195 * s),
    )
    rotor(a, key + "_abad_rotor", (-0.0642303 * f, 0, 0))
    rigid(
        a,
        key + "_shoulder",
        "cylinder",
        (0, s * 0.045, 0),
        (0.038, 0.042),
        euler=(1.570796327, 0, 0),
    )
    visual(a, key + "_abad")
    h = tag(a, "body", name=key + "_hip", pos=(0, s * OFFSET, 0))
    joint(h, motors, key + "_hip_joint", (0, 1, 0), (-76, 160) if f > 0 else (-56, 180))
    inertia(
        h,
        0.482,
        (-0.00212, -0.0212 * s, -0.0184),
        (0.00101, 0.000983, 0.000347, 0.0000223 * s, -0.0000385, 0.000199 * s),
    )
    rotor(h, key + "_hip_rotor", (0, -0.07577 * s, 0))
    rotor(h, key + "_knee_rotor", (0, -0.0342303 * s, 0))
    rigid(h, key + "_thigh", "capsule", (0, 0, -0.057), (0.016, 0.055))
    rigid(h, key + "_hub", "cylinder", (0, 0.001 * s, 0), (0.041, 0.021), euler=(1.570796327, 0, 0))
    visual(h, key + "_hip")
    k = tag(h, "body", name=key + "_knee", pos=(0, 0, -UPPER))
    joint(k, motors, key + "_knee_joint", (0, 1, 0), (-145, -30))
    inertia(
        k,
        0.116,
        (0.0006, -0.0000472, -0.0893),
        (0.000668, 0.000674, 0.0000154, 0.000000003, 0.0000237, 0.000000603),
    )
    rigid(k, key + "_calf", "capsule", (0, 0, -0.076), (0.0115, 0.074))
    xyz = (TOE_X, 0, -LOWER)
    rigid(
        k,
        key + "_pad",
        "sphere",
        xyz,
        (FOOT,),
        priority=2,
        friction=(1.05, 0.005, 0.0004),
        solref=(0.005, 1),
        solimp=(0.93, 0.99, 0.002),
    )
    tag(k, "site", name=key + "_toe", pos=xyz, size=0.002, rgba=(0, 0, 0, 0))
    visual(k, key + "_knee")


def cargo_inertia(loaded):
    """Rigid 135 g tray, plus the 9+6 balls drawn in the two layers."""
    empty_mass = 0.135
    tray_com = 0.048
    if not loaded:
        return empty_mass, tray_com, (0.00052, 0.00052, 0.00064)
    radius, ball_mass = 0.020, 0.0027
    mass = empty_mass + 15 * ball_mass
    com = (empty_mass * tray_com + ball_mass * (9 * 0.034 + 6 * 0.074)) / mass
    dx = 0.00052 + empty_mass * (tray_com - com) ** 2
    dy = dx
    dz = 0.00064
    for z in (0.034, 0.074):
        for x in (-0.041, 0.0, 0.041):
            if z > 0.05 and x == 0:
                continue
            for y in (-0.041, 0.0, 0.041):
                sphere = 2 * radius**2 / 3
                dx += ball_mass * (sphere + y * y + (z - com) ** 2)
                dy += ball_mass * (sphere + x * x + (z - com) ** 2)
                dz += ball_mass * (sphere + x * x + y * y)
    return mass, com, (dx, dy, dz)


def add_robot(world, motors, visual=lambda *_: None, loaded=False):
    root = tag(world, "body", name="cyberdog2", pos=(0, 0, 0.245))
    tag(root, "freejoint", name="floating_base")
    inertia(
        root,
        4.03,
        (0.0273, -0.000242, 0.0143),
        (0.01850, 0.0517, 0.0483, -0.000173, -0.0102, -0.0000283),
    )
    rigid(root, "torso", "box", (0, 0, -0.006), (0.115, 0.081, 0.066))
    rigid(root, "chest", "ellipsoid", (0.16, 0, 0), (0.071, 0.05, 0.07))
    rigid(root, "neck", "capsule", (0.165, 0, 0.097), (0.036, 0.043))
    rigid(root, "head", "ellipsoid", (0.218, 0, 0.146), (0.073, 0.044, 0.050))
    for side in (-1, 1):
        rigid(root, "ear" + str(side), "sphere", (0.189, side * 0.029, 0.204), (0.007,))
    visual(root, "body")
    # Camera axes in OpenGL: +X right, +Y up and the lens looks down -Z.
    # MuJoCo uses principal offsets, not absolute pixel coordinates.
    tag(
        root,
        "camera",
        name="front_rgb",
        pos=POSITION,
        xyaxes=(*ROTATION[0], *(-np.array(ROTATION[1]))),
        resolution=(WIDTH, HEIGHT),
        sensorsize=(6.4, 4.8),
        focalpixel=(FX, FY),
        principalpixel=(WIDTH / 2 - CX, CY - HEIGHT / 2),
        ipd=0,
    )
    tag(
        root, "site", name="imu", pos=(0.0334, -0.0172765, 0.0510469), size=0.004, rgba=(0, 0, 0, 0)
    )
    cargo = tag(root, "body", name="cargo", pos=(-0.025, 0, BIN_BASE))
    mass, com, diag = cargo_inertia(loaded)
    tag(cargo, "inertial", mass=mass, pos=(0, 0, com), diaginertia=diag)
    half = (BIN_TOP - BIN_BASE) / 2
    rigid(cargo, "tray_envelope", "box", (0, 0, half), (0.07, 0.07, half))
    visual(cargo, "cargo")
    for leg in LEGS:
        add_leg(root, motors, *leg, visual)
    return root


def proprioception(root):
    """Only channels with a physical counterpart. IMU axes coincide with body axes."""
    bank = tag(root, "sensor")
    tag(bank, "gyro", site="imu", name="body_rate")
    tag(bank, "accelerometer", site="imu", name="specific_force")
    for sensor in ("jointpos", "jointvel"):
        for key, *_ in LEGS:
            for joint_name in ("abad", "hip", "knee"):
                joint = key + "_" + joint_name + "_joint"
                tag(bank, sensor, joint=joint, name=joint + "_" + sensor)


def model_root():
    root = ET.Element("mujoco", model="Xiaomi Cup | CyberDog 2")
    tag(
        root,
        "compiler",
        angle="radian",
        autolimits="true",
        inertiafromgeom="false",
        meshdir="assets",
        texturedir="assets",
        balanceinertia="false",
    )
    tag(
        root,
        "option",
        timestep=DT,
        integrator="implicitfast",
        gravity=(0, 0, -9.81),
        iterations=24,
        tolerance=1e-9,
        cone="elliptic",
        impratio=5,
    )
    tag(root, "size", memory="32M")
    tag(root, "statistic", center=(6.5, 0.035, 0.23), extent=1)
    vis = tag(root, "visual")
    tag(vis, "global", offwidth=1440, offheight=960, azimuth=227, elevation=-20)
    tag(vis, "quality", offsamples=4, shadowsize=2048)
    tag(vis, "map", znear=0.02, zfar=80, shadowscale=0.65, shadowclip=1.6)
    tag(
        vis,
        "headlight",
        ambient=(0.36, 0.37, 0.40),
        diffuse=(0.44, 0.44, 0.44),
        specular=(0.28, 0.28, 0.28),
    )
    tag(root, "asset")
    tag(root, "worldbody")
    tag(root, "actuator")
    proprioception(root)
    return root
