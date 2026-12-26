"""The course, photographed and collided with in the same MuJoCo world."""

from math import cos, pi, radians, sin, tan
from xml.etree import ElementTree as ET

import numpy as np
from simulator import ORIGIN, Problem

from . import paint
from .assets import png, rgba, visuals
from .drive import FOOT, NOMINAL, toe_solutions
from .engine import mj
from .robot import add_robot, decorative, model_root, tag, value

DEFAULT = Problem(1, 2, "left", 2.4, 2.8)
ANGLE = radians(20)
INCLINE = 4 / 3
RISE = INCLINE * tan(ANGLE)


def surface(x, y):
    if -3 < x < 1:
        if 0.5 < y < 1.5:
            return min(1.0 - x, x + 3.0, INCLINE) * tan(ANGLE)
        if -1.5 < y < -0.5 and 0.10 <= (1.0 - x) % 0.5 <= 0.40:
            return 0.05
    return 0.0


def texture(asset, files, name, source, **options):
    path = name + ".png"
    files[path] = source
    tag(asset, "texture", name=name, type="2d", file=path)
    tag(
        asset,
        "material",
        name=name,
        texture=name,
        texuniform="false",
        texrepeat=(1, 1),
        specular=0.035,
        shininess=0.06,
        **options,
    )


def ground(world, name, kind, pos, size, shade=None, **attrs):
    colour = {"rgba": rgba(shade)} if shade else {}
    return tag(
        world,
        "geom",
        name=name,
        type=kind,
        pos=pos,
        size=size,
        contype=1,
        conaffinity=2,
        friction=(1, 0.005, 0.0004),
        solref=(0.008, 1.0),
        solimp=(0.90, 0.975, 0.002),
        **colour,
        **attrs,
    )


def block(world, name, x, y, z, w, d, h, colour=None, **attrs):
    return ground(world, name, "box", (x, y, z), (w / 2, d / 2, h / 2), colour, **attrs)


def panel(world, material, x, y, z, w, h, yaw=0):
    # The local +Z face is the front of a textured sign.
    return tag(
        world,
        "geom",
        type="box",
        pos=(x, y, z),
        size=(w / 2, h / 2, 0.001),
        xyaxes=(cos(yaw), sin(yaw), 0, 0, 0, 1),
        material=material,
        contype=0,
        conaffinity=0,
    )


def decor(world, x, y, z, w, d, h, col, **attrs):
    return decorative(world, "box", rgba(col), pos=(x, y, z), size=(w / 2, d / 2, h / 2), **attrs)


def course(world, asset, files, p, layout):
    texture(asset, files, "circuit", paint.track(layout))
    block(world, "course", 0, 0, -0.035, 19.6, 3.6, 0.07, material="circuit")
    block(world, "floor", 0, 0, -0.09, 31, 18, 0.176, "c9ced2")
    for i in range(8):
        block(world, "stone_" + str(i + 1), 0.75 - i * 0.5, -1, 0.025, 0.30, 1, 0.05, "565e67")
    length = INCLINE / cos(ANGLE)
    for i, side in enumerate([-1, 1]):
        angle = side * ANGLE
        block(
            world,
            "ramp_" + str(i),
            -1 + side * INCLINE - 0.025 * sin(angle),
            1,
            RISE / 2 - 0.025 * cos(angle),
            length,
            1,
            0.05,
            "4b5660",
            euler=(0, angle, 0),
        )
    block(world, "ramp_top", -1, 1, RISE / 2, INCLINE, 1, RISE, "505e69")
    # Side fascias of the ramp sit below its top surface.
    for s in (-1, 1):
        for j in range(12):
            dz = (j + 0.5) * RISE / 12
            for edge in (-1, 1):
                decor(
                    world,
                    -1 + edge * (2 - (j + 0.5) * INCLINE / 12),
                    1 + s * 0.491,
                    dz / 2 - 0.012,
                    INCLINE / 12,
                    0.012,
                    dz,
                    "434f59",
                )
    gx, lx = -3 - p.rail, -3 - p.lamp
    for i, s in enumerate((-1, 1)):
        y = -1 + s * 0.565
        block(world, "gate_base" + str(i), gx, y, 0.013, 0.24, 0.115, 0.026, "222a32")
        block(world, "gate_post" + str(i), gx, y, 0.23, 0.064, 0.055, 0.44, "ef242e")
        decor(world, gx, y, 0.14, 0.067, 0.058, 0.054, "f9faf9")
        y = 1 + s * 0.615
        block(world, "lamp_base" + str(i), lx, y, 0.011, 0.235, 0.12, 0.022, "202831")
        ground(world, "light_post" + str(i), "cylinder", (lx, y, 0.69), (0.014, 0.69), "7b8792")
    block(world, "height_bar", gx, -1, 0.45, 0.1, 1.1, 0.1, "ec2029")
    block(world, "light_beam", lx, 1, 1.38, 0.026, 1.23, 0.026, "23303d")
    ground(world, "lamp_cord", "cylinder", (lx, 1, 1.09), (0.003, 0.285), "202831")
    ground(world, "lamp_socket", "cylinder", (lx, 1, 0.812), (0.037, 0.022), "232c39")
    tag(asset, "material", name="amber", rgba=(1, 0.736, 0.01, 1), emission=0.4, specular=0.22)
    ground(world, "yellow_light", "sphere", (lx, 1, 0.7), (0.1,), material="amber")
    block(world, "dock", ORIGIN, -1.505, 0.08, 0.36, 0.075, 0.16, "242e38")
    decor(world, ORIGIN, -1.466, 0.135, 0.18, 0.005, 0.011, "6bffdb")
    for side in (-1, 1):
        decor(world, ORIGIN + 0.111 * side, -1.462, 0.066, 0.046, 0.019, 0.05, "859aa4")
    for code, zone, x, y, direction in (
        ("A-" + str(p.a), "A", 9.48, 0, -1),
        ("B-" + str(p.b), "B", -8.52, 0, 1),
        (p.arrow, "arrow", 1.05, -0.17, 1),
    ):
        texture(asset, files, zone, png(paint.board(code)))
        w = 0.25 if zone == "arrow" else 0.20
        block(world, zone + "_foot", x, y, 0.014, 0.24, 0.16, 0.028, "283341")
        ground(world, zone + "_stem", "cylinder", (x, y, 0.317), (0.014, 0.30), "86929e")
        block(world, zone + "_sign", x, y, 0.7, 0.02, w + 0.012, 0.212, "1b2530")
        panel(world, zone, x + direction * 0.0115, y, 0.7, w, 0.20, direction * pi / 2)


def hall(world, asset, files):
    texture(asset, files, "billboard", paint.banner())
    tag(
        asset,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=(0.28, 0.39, 0.53),
        rgb2=(0.78, 0.85, 0.91),
        width=512,
        height=512,
    )
    for x in (-8.0, 0.0, 8.0):
        tag(
            world,
            "light",
            pos=(x, -2, 5),
            dir=(0.21, 0.29, -1),
            directional="false",
            cutoff=65,
            attenuation=(1, 0.02, 0.026),
            diffuse=(0.58, 0.57, 0.55),
            specular=(0.54, 0.52, 0.51),
            castshadow="false",
        )
    for side in [-1, 1]:
        y = side * 3.03
        decor(world, 0, y, 0.211, 22, 0.11, 0.43, "1b2b3e")
        for x in np.arange(-8.8, 10.0, 4.4):
            panel(world, "billboard", x, y - side * 0.057, 0.22, 4.28, 0.4, 0.0 if side > 0 else pi)
        decor(world, 0, side * 7.7, 2.25, 27, 0.23, 4.5, "aec0cf")
        for j in range(-7, 8):
            decor(world, 1.79 * j, side * 7.53, 2.4, 0.085, 0.14, 4.8, "758ba2")
            decor(world, 1.79 * j + 0.88, side * 7.56, 3.45, 1.6, 0.045, 1.93, "e8f4fd")
        for level in range(4):
            z = 0.16 + 0.26 * level
            y = side * (3.95 + 0.77 * level)
            decor(world, 0, y, z / 2, 22, 0.80, z, "657c92")
            for j in range(-20, 21):
                if j % 9 in (0,):
                    continue
                shade = ("265b83", "2a618b", "3776a1", "294d70", "4785b0")[(j * 7 + level * 3) % 5]
                if (j + 6 * level) % 23 == 7:
                    shade = "f28a3d"
                decor(world, j * 0.519, y, z + 0.19, 0.445, 0.39, 0.07, shade)
                decor(
                    world,
                    j * 0.519,
                    y + side * 0.17,
                    z + 0.34,
                    0.443,
                    0.072,
                    0.32,
                    shade,
                    euler=(-side * 0.17, 0, 0),
                )
        x = side * 10.54
        decor(world, x, 0, 0.211, 0.11, 6.15, 0.43, "1b2b3e")
        panel(world, "billboard", x - side * 0.057, 0, 0.22, 4.20, 0.4, -side * pi / 2)
        decor(world, side * 13, 0, 2.4, 0.25, 15.4, 4.8, "acc1d3")
        for j in range(-4, 5):
            decor(world, side * 12.81, j * 1.6, 2.65, 0.14, 0.09, 4.25, "72859c")
            decor(world, side * 12.84, j * 1.6 + 0.78, 3.24, 0.06, 1.46, 2.04, "e1eef9")


def build(p=DEFAULT, loaded=True, full=True, layout="standard"):
    root = model_root()
    world, asset = root.find("worldbody"), root.find("asset")
    files = {}
    course(world, asset, files, p, layout)
    hall(world, asset, files)
    add_robot(
        world,
        root.find("actuator"),
        visuals(asset, files, loaded) if full else lambda *_: None,
        loaded=loaded,
    )
    rootbody = world.find("body[@name='cyberdog2']")
    rootbody.set("pos", "6.50 0 .24")
    rootbody.set("quat", "0.7071067812 0 0 0.7071067812")
    # A directional light covering the moving robot, fixed in world orientation.
    tag(
        rootbody,
        "light",
        name="skylight",
        mode="track",
        pos=(2, 2, 5),
        dir=(-0.4, -0.4, -1),
        directional="true",
        diffuse=(0.49, 0.48, 0.46),
        specular=(0.50, 0.52, 0.55),
        castshadow="true",
    )
    # A valid unforced initial pose for external MJCF viewers.
    q = toe_solutions([(x, y, FOOT) for x, y in NOMINAL], (0, 0, 0.24), 0.0, 0.0)
    # Rest transforms and hinge references cancel, retaining the same kinematics
    # while allowing model.qpos0 to open in any MJCF viewer with feet on the mat.
    for j, angle in zip(rootbody.iter("joint"), q):
        j.set("ref", value(angle))
        link = rootbody.find(".//body[@name='" + j.get("name")[:-6] + "']")
        axis = np.fromstring(j.get("axis"), sep=" ")
        link.set("quat", value((cos(angle / 2), *(axis * sin(angle / 2)))))
    if full:
        texture(asset, files, "cargo_badge", paint.badge())
        bin_body = rootbody.find("body[@name='cargo']")
        for i in range(4):
            a = i * pi / 2
            panel(bin_body, "cargo_badge", sin(a) * 0.07, -cos(a) * 0.07, 0.089, 0.097, 0.032, a)
    tag(tag(root, "keyframe"), "key", name="start", qpos=(6.5, 0, 0.24, 2**-0.5, 0, 0, 2**-0.5, *q))
    tag(
        rootbody,
        "camera",
        name="track",
        mode="track",
        pos=(-0.84, 0.92, 0.43),
        xyaxes=(-0.738, -0.674, 0, 0.219, -0.24, 0.945),
        fovy=38,
    )
    tag(world, "camera", name="course_top", pos=(0, 0, 16.7), xyaxes=(1, 0, 0, 0, 1, 0), fovy=50)
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode"), files


def compile_field(p=DEFAULT, loaded=True, full=True, layout="standard"):
    xml, assets = build(p, loaded, full, layout)
    return mj.MjModel.from_xml_string(xml, assets=assets)
