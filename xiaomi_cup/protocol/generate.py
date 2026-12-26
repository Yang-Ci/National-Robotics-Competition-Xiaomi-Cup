"""Regenerate checked-in bindings with the locally installed lcm-gen 1.5.3."""

import subprocess
import tempfile
from pathlib import Path


def main():
    package = Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory() as temp:
        subprocess.run(
            [
                "lcm-gen",
                "-p",
                "--package-prefix=cup.wire",
                "--ppath",
                temp,
                str(package / "protocol" / "robot.lcm"),
            ],
            check=True,
        )
        out = package / "cup" / "wire"
        out.mkdir(exist_ok=True)
        for source in (Path(temp) / "cup" / "wire").glob("*.py"):
            data = source.read_text(encoding="utf8").rstrip() + "\n"
            (out / source.name).write_bytes(data.encode("utf8"))


if __name__ == "__main__":
    main()
