"""Package a standalone desktop simulation, excluding all hardware interfaces."""

import argparse
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

from .export import export

SCENE = Path(__file__).resolve().parents[1]
CONTROLLER = [
    "__init__",
    "benchmark",
    "config",
    "controller",
    "ground_vision",
    "inertial",
    "lane",
    "local_filter",
    "onboard",
    "opening",
    "preview_control",
    "ribbon",
    "rig",
    "light",
    "model",
    "motion",
    "route",
    "safety",
    "sim",
    "survey",
    "trajectory",
    "vision",
]


def create(directory):
    """Include only known application files, irrespective of the working tree."""
    root = Path(directory)
    root.mkdir(exist_ok=True, parents=True)
    files = set()

    def copy(source, name):
        dst = root / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        data = source.read_bytes()
        if dst.suffix == ".cmd":
            data = data.replace(b"\r\n", b"\n").replace(b"\n", b"\r\n")
        dst.write_bytes(data)
        files.add(dst)

    for name in (
        "launch.cmd",
        "requirements-mujoco.txt",
        "MUJOCO.md",
        "front.py",
        "sensors.py",
        "simulator.py",
        "assets/cyberdog2/LICENSE",
        "assets/cyberdog2/NOTICE",
        "assets/cyberdog2/mujoco.zip",
        "physics/web/view.js",
        "physics/web/style.css",
        "physics/web/index.html",
    ):
        copy(SCENE / name, "scene/" + name)
    for module in (SCENE / "physics").glob("*.py"):
        copy(module, "scene/physics/" + module.name)
    for name in ["course.yaml", *(key + ".py" for key in CONTROLLER)]:
        path = Path("xiaomi_cup/cup") / name
        copy(SCENE.parent / path, path)
    copy(SCENE / "MUJOCO.md", "README.md")
    copy(SCENE / "launch.cmd", "启动仿真.cmd")
    native = root / "原生窗口.cmd"
    native.write_bytes(b'@echo off\r\ncall "%~dp0scene\\launch.cmd" native\r\n')
    files.add(native)
    model = export(root)
    files.add(model)
    # Take only the assets that are referenced by this exported scene.
    for asset in ET.parse(model).findall("asset/*[@file]"):
        files.add(root / "assets" / asset.get("file"))
    files.update([root / "assets/LICENSE", root / "assets/NOTICE"])
    return sorted(files)


def archive(directory, path, files):
    with ZipFile(path, "w", compression=ZIP_DEFLATED, compresslevel=6) as z:
        for f in sorted(files):
            z.write(f, Path("MuJoCo") / f.relative_to(directory))
    with ZipFile(path) as z:
        bad = z.testzip()
        if bad:
            raise ValueError(f"Corrupt file in bundle: {bad}")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=Path("dist/MuJoCo"))
    args = parser.parse_args()
    root = args.directory
    files = create(root)
    print(archive(root, root.parent / "CyberDog2-MuJoCo.zip", files))


if __name__ == "__main__":
    main()
