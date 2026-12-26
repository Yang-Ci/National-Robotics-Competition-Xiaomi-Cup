"""Shared render meshes, with coarse primitives used exclusively for contacts."""

import json
from functools import lru_cache
from pathlib import Path
from zipfile import ZipFile

import cv2

from .robot import tag


def rgba(hexcode, alpha=1.0):
    return (*(int(hexcode[i : i + 2], 16) / 255 for i in range(0, 6, 2)), alpha)


def png(image):
    ok, data = cv2.imencode(".png", image, [cv2.IMWRITE_PNG_COMPRESSION, 3])
    if not ok:
        raise RuntimeError("Cannot encode scene texture")
    return data.tobytes()


@lru_cache(maxsize=1)
def dog_assets():
    source = Path(__file__).resolve().parents[1] / "assets/cyberdog2/mujoco.zip"
    with ZipFile(source) as z:
        manifest = json.loads(z.read("manifest.json"))
        return manifest, {name + ".msh": z.read(name + ".msh") for name in manifest}


def visuals(asset, files, loaded):
    manifest, contents = dog_assets()
    files.update(contents)
    colors = set()
    for name, info in manifest.items():
        shade = info["color"]
        tag(asset, "mesh", name=name, file=name + ".msh", smoothnormal="false")
        if shade in colors:
            continue
        colors.add(shade)
        gloss = shade in ("0b0d13", "050610", "0a1c2e", "050911")
        tag(
            asset,
            "material",
            name="coat_" + shade,
            rgba=rgba(shade),
            specular=0.86 if gloss else 0.36,
            shininess=0.68 if gloss else 0.31,
            emission=0.9 if shade == "159dff" else 0.0,
        )

    def add(body, key):
        prefix = key
        if key.endswith("_knee"):
            prefix = "FL_knee"
        if key.endswith("_hip"):
            prefix = "F" + key[1:]
        for name, info in manifest.items():
            balls = key == "cargo" and info["part"] == "payload"
            if info["part"] != prefix and not balls:
                continue
            tag(
                body,
                "geom",
                type="mesh",
                mesh=name,
                group=2,
                name="balls" if balls else key + "_" + info["color"],
                material="coat_" + info["color"],
                contype=0,
                conaffinity=0,
                mass=0,
                **({"rgba": (1, 0.92, 0.8, 0)} if balls and not loaded else {}),
            )

    return add
