"""Write a portable, relative-path MJCF with binary meshes and PNG textures."""

import argparse
from pathlib import Path

import mujoco as mj
from simulator import Problem

from .field import DEFAULT, build


def export(directory, problem=DEFAULT, loaded=True):
    directory = Path(directory)
    xml, files = build(problem, loaded)
    # Avoid overwriting unrelated geometry, especially when moving an exported XML.
    assets = directory / "assets"
    assets.mkdir(parents=True, exist_ok=True)
    for filename, content in files.items():
        (assets / filename).write_bytes(content)
    notice = Path(__file__).resolve().parents[1] / "assets" / "cyberdog2"
    for name in ("LICENSE", "NOTICE"):
        (assets / name).write_bytes((notice / name).read_bytes())
    path = directory / "arena.xml"
    path.write_text(xml, encoding="utf8")
    m = mj.MjModel.from_xml_path(str(path))
    if (m.nq, m.nv, m.nu) != (19, 18, 12):
        raise RuntimeError("Unexpected CyberDog joint layout")
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, nargs="?", default=Path("dist/mujoco"))
    parser.add_argument("--a", type=int, choices=(1, 2), default=DEFAULT.a)
    parser.add_argument("--b", type=int, choices=(1, 2), default=DEFAULT.b)
    parser.add_argument("--arrow", choices=("left", "right"), default=DEFAULT.arrow)
    parser.add_argument("--lamp", type=float, default=DEFAULT.lamp)
    parser.add_argument("--rail", type=float, default=DEFAULT.rail)
    parser.add_argument("--empty", action="store_true")
    args = parser.parse_args()
    print(
        export(
            args.directory,
            Problem(args.a, args.b, args.arrow, args.lamp, args.rail),
            not args.empty,
        )
    )


if __name__ == "__main__":
    main()
