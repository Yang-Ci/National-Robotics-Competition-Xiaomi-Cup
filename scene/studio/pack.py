"""Export the real arena once. Controls receive no track or camera transforms."""

import json
import shutil
import sys
from dataclasses import asdict
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from physics import field, paint
from physics.assets import png
from physics.bundle import CONTROLLER


def number_list(a):
    return np.asarray(a).round(9).tolist()


def dynamic(name):
    if name.startswith("gate_") or name == "height_bar":
        return "rail"
    if name.startswith(("lamp_", "light_post")) or name in ("light_beam", "yellow_light"):
        return "lamp"
    return ""


def physics(xml):
    # Keep every contact, hinge, sensor, camera, inertia and actuator. Visual-only
    # meshes and lights go to WebGL so they don't occupy a second copy in WASM.
    root = ET.fromstring(xml)
    root.find("asset").clear()
    root.find("size").set("memory", "6M")
    for parent in root.iter():
        for child in list(parent):
            if child.tag == "light" or (child.tag == "geom" and child.get("contype") == "0"):
                parent.remove(child)
            elif child.tag == "geom":
                child.attrib.pop("material", None)
    return ET.tostring(root, encoding="unicode")


def scene(model):
    import front

    static, links, movers = [], [], {}
    for i in range(model.ngeom):
        g = model.geom(i)
        if int(g.group[0]) == 3:
            continue
        name = g.name
        body = int(g.bodyid[0])
        mat = int(g.matid[0])
        material = model.mat(mat).name if mat >= 0 else ""
        shade = model.mat_rgba[mat] if mat >= 0 else model.geom_rgba[i]
        color = "".join(f"{round(255 * c):02x}" for c in shade[:3])
        shape = mj.mjtGeom(int(g.type[0])).name.removeprefix("mjGEOM_").lower()
        if shape == "mesh":
            # The source MSH is already expressed in the parent body's frame.
            links.append([body, model.mesh(int(g.dataid[0])).name, color, name == "balls"])
            continue
        move = dynamic(name)
        if move:
            movers[name] = move
        elif not name and abs(g.pos[0] + 3 + field.DEFAULT.rail) < 1e-8 and g.pos[1] < 0:
            move = "rail"  # reflective stripes on the two posts
        static.append(
            [
                body,
                shape,
                number_list(g.pos),
                number_list(g.quat),
                number_list(g.size),
                color,
                material,
                move,
                name,
            ]
        )
    return {
        "objects": static,
        "links": links,
        "movers": movers,
        "cargo": model.body("cargo").id,
        "optics": front.description(),
    }


def main(folder):
    from simulator import chapters

    folder.mkdir(parents=True, exist_ok=True)
    spec = {"problem": asdict(field.DEFAULT), "stages": chapters(field.DEFAULT)[0]}
    (folder / "defaults.json").write_text(json.dumps(spec), encoding="utf8")
    xml, assets = field.build()
    m = mj.MjModel.from_xml_string(xml, assets=assets)
    stripped = physics(xml)
    minimal = mj.MjModel.from_xml_string(stripped)
    for name in (
        "body_mass",
        "body_inertia",
        "jnt_axis",
        "jnt_range",
        "qpos0",
        "cam_pos",
        "cam_quat",
    ):
        np.testing.assert_allclose(getattr(minimal, name), getattr(m, name), atol=1e-10)
    assert minimal.nu == 12 and minimal.nq == 19 and minimal.nsensordata == 30
    (folder / "plant.xml").write_text(stripped, encoding="utf8")
    (folder / "field.json").write_text(json.dumps(scene(m), separators=(",", ":")), encoding="utf8")
    for layout in paint.LAYOUTS:
        (folder / (layout + ".png")).write_bytes(paint.track(layout))
    labels = ["A-1", "A-2", "B-1", "B-2", "left", "right"]
    for label in labels:
        (folder / (label + ".png")).write_bytes(png(paint.board(label)))
    for name in ["billboard.png", "cargo_badge.png"]:
        (folder / name).write_bytes(assets[name])
    textures = [name + ".png" for name in [*paint.LAYOUTS, *labels, "billboard", "cargo_badge"]]
    listing = {"controller": CONTROLLER, "assets": ["plant.xml", "field.json", *textures]}
    (folder / "files.json").write_text(json.dumps(listing), encoding="utf8")
    shutil.copyfile("assets/cyberdog2/mujoco.zip", folder / "dog.zip")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
