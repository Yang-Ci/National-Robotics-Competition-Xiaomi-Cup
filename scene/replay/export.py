"""Export genuine full-run chapters for the static viewer. Needs FFmpeg with libx264."""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
from contextlib import contextmanager
from pathlib import Path

import cv2
import numpy as np

from .cinema import Cinematographer

# Choose a representative real frame for each chapter's thumbnail.
POSTERS = (0.25, 0.64, 0.77, 0.08, 0.46, 0.449, 0.39, 0.61, 0.65, 0.30, 0.14, 0.27, 0.6, 0.83)


def write_image(path, image):
    if not cv2.imwrite(str(path), image, [cv2.IMWRITE_JPEG_QUALITY, 92]):
        raise OSError(f"Could not write {path}")


def metadata(path):
    return json.loads((path / "take.json").read_text(encoding="utf8"))


def compact(meta):
    """Video and telemetry use the same integer ticks, including repeated RGB exposures."""
    actions, messages, track, references = [], [], [], []
    for row in meta["rows"]:
        action = row["name"]
        if action not in actions:
            actions.append(action)
        if row["speech"] not in messages:
            messages.append(row["speech"])
        # The referee compares the estimator to the simulator only after
        # the exposure is logged. The player never runs a controller.
        features = "lane" if row["kind"] == "curve" else ",".join(row.get("landmarks", ()))
        if features not in references:
            references.append(features)
        bias = row.get("error_cm")
        gap = row.get("lamp_gap")
        track.append(
            [
                actions.index(action),
                row["frame"],
                round(row["distance"] * 1000),
                round(row["speed"] * 1000),
                round(row["pitch"] * 10),
                int(row["loaded"]),
                row["count"],
                messages.index(row["speech"]),
                round(bias * 10, 1) if bias is not None else None,  # mm, same precision as log
                references.index(features),
                round(gap * 1000) if gap is not None else None,
            ]
        )
    return {
        **{k: v for k, v in meta.items() if k != "rows"},
        "references": references,
        "actions": actions,
        "messages": messages,
        "track": track,
    }


def site(take, dest):
    """Update only viewer files, without re-encoding the recordings."""
    dest.mkdir(parents=True, exist_ok=True)
    web = Path(__file__).with_name("web")
    for asset in web.iterdir():
        if asset.is_file():
            shutil.copyfile(asset, dest / asset.name)
    credits = Path(__file__).resolve().parents[1] / "assets" / "cyberdog2"
    for name in ("NOTICE", "LICENSE"):
        shutil.copyfile(credits / name, dest / (name + ".txt"))
    # Use the same image files for the local documentation and the public README.
    docs = Path(__file__).resolve().parents[2] / "docs"
    (dest / "docs").mkdir(exist_ok=True)
    for name in ("replay.webp", "mujoco-guidance.png"):
        shutil.copyfile(docs / name, dest / "docs" / name)
    recording = compact(metadata(take))
    recording["revision"] = hashlib.sha256((take / "take.json").read_bytes()).hexdigest()[:10]
    track = recording.pop("track")
    recording["track"] = {}
    vision = recording.pop("vision")
    recording["vision"] = {}
    recording["overlays"] = []

    def dump(value):
        return json.dumps(value, separators=(",", ":"), ensure_ascii=False, allow_nan=False)

    # Keep the first request small. Only the two S bends need pixel coordinates.
    for i, phase in enumerate(recording["phases"]):
        stop = (
            recording["phases"][i + 1]["first"]
            if i + 1 < len(recording["phases"])
            else recording["frames"]
        )
        ticks = track[phase["first"] : stop]
        payload = f"window.RECORDING.track[{i}]={dump(ticks)};\n"
        (dest / f"track-{i + 1:02}.js").write_bytes(payload.encode("utf8"))
        frames = {k: v for k, v in vision.items() if phase["first"] <= int(k) < stop}
        if frames:
            recording["overlays"].append(i + 1)
            payload = f"Object.assign(window.RECORDING.vision,{dump(frames)});\n"
            (dest / f"lines-{i + 1:02}.js").write_bytes(payload.encode("utf8"))
    (dest / "take.js").write_bytes(("window.RECORDING=" + dump(recording) + ";\n").encode("utf8"))
    # Browsers may have cached the previous site while a new recording was deployed.
    template = (web / "index.html").read_text(encoding="utf8")
    for name in ("take.js", "player.js", "style.css"):
        version = hashlib.sha256((dest / name).read_bytes()).hexdigest()[:10]
        template = template.replace(f'"{name}"', f'"{name}?v={version}"')
    (dest / "index.html").write_bytes(template.encode("utf8"))
    (dest / ".nojekyll").touch()


@contextmanager
def encoder(path, size, fps):
    """Closed GOPs, seekable MP4, no platform-specific codecs or audio track."""
    program = os.environ.get("FFMPEG", "ffmpeg")
    target = path.with_suffix(".part.mp4")
    command = [
        program,
        "-hide_banner",
        "-loglevel",
        "error",
        "-nostdin",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s",
        size,
        "-r",
        str(fps),
        "-i",
        "-",
        "-an",
        "-pix_fmt",
        "yuv420p",
        "-c:v",
        "libx264",
        "-preset",
        "medium",
        "-threads",
        "4",
        "-crf",
        "19",
        "-g",
        str(2 * fps),
        "-movflags",
        "+faststart",
        "-maxrate",
        "3800k",
        "-bufsize",
        "7600k",
        str(target),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
        try:
            yield proc.stdin
        finally:
            proc.stdin.close()
        code = proc.wait()
        if code:
            raise subprocess.CalledProcessError(code, command)
    target.replace(path)


def export(take, dest, stages):
    cv2.setNumThreads(1)
    meta = metadata(take)
    poses = np.load(take / "positions.npy", allow_pickle=False)
    if len(poses) != meta["frames"] or len(meta["rows"]) != len(poses) or len(meta["phases"]) != 14:
        raise ValueError("A complete fourteen-stage recording is required")
    target = dest / "media"
    target.mkdir(exist_ok=True, parents=True)
    renderer = Cinematographer(poses, meta)
    try:
        for stage in stages:
            name = f"{stage:02}"
            start, stop = renderer.starts[stage - 1 : stage + 1]
            poster = start + int((stop - start) * POSTERS[stage - 1])
            print("Chapter", name, meta["phases"][stage - 1]["name"], start, stop, flush=True)
            last = None
            with (
                encoder(target / f"{name}.mp4", "1280x720", meta["fps"]) as outside,
                encoder(target / f"{name}-front.mp4", "640x480", meta["fps"]) as front,
            ):
                for tick in range(start, stop):
                    index = meta["rows"][tick]["frame"]
                    if index != last:
                        rgb = cv2.imread(str(take / "rgb" / f"{index:05}.png"))
                        if rgb is None or rgb.shape != (480, 640, 3):
                            raise ValueError(f"Missing RGB exposure {index}")
                        last = index
                    frame = renderer.frame(tick)
                    if tick == poster:
                        write_image(target / f"{name}.jpg", frame)
                        write_image(
                            target / f"{name}-small.jpg",
                            cv2.resize(frame, (320, 180), interpolation=cv2.INTER_AREA),
                        )
                    if tick == start:
                        write_image(target / f"{name}-front.jpg", rgb)
                    outside.write(frame)
                    front.write(rgb)
    finally:
        renderer.close()


def encode_compact(target, inputs, filters, crf):
    program = os.environ.get("FFMPEG", "ffmpeg")
    temp = target.with_suffix(".part.mp4")
    sources = [part for path in inputs for part in ("-i", str(path))]
    subprocess.run(
        [
            program,
            "-hide_banner",
            "-loglevel",
            "error",
            "-nostdin",
            "-y",
            *sources,
            "-an",
            "-filter_complex",
            filters,
            "-pix_fmt",
            "yuv420p",
            "-c:v",
            "libx264",
            "-preset",
            "slow",
            "-threads",
            "4",
            "-crf",
            str(crf),
            "-g",
            "60",
            "-movflags",
            "+faststart",
            str(temp),
        ],
        check=True,
    )
    temp.replace(target)


def pair(folder, n):
    # Both views travel in one frame. A slow second download cannot stall the inset.
    encode_compact(
        folder / f"{n:02}-pair.mp4",
        [folder / f"{n:02}.mp4", folder / f"{n:02}-front.mp4"],
        "[0:v]scale=512:288:flags=lanczos[a];"
        "[1:v]scale=320:240:flags=lanczos,pad=320:288:0:0[b];"
        "[a][b]hstack=inputs=2",
        33,
    )


def lightweight(dest, stages):
    """Create low-bandwidth copies from the same frames, keeping the original timestamps."""
    folder = dest / "media"
    for n in stages:
        print("Lightweight", n, flush=True)
        pair(folder, n)
        for suffix, width, crf in (("", 512, 33), ("-front", 320, 31)):
            name = f"{n:02}{suffix}"
            encode_compact(
                folder / f"{name}-lite.mp4",
                [folder / f"{name}.mp4"],
                f"scale={width}:-2:flags=lanczos",
                crf,
            )
            img = cv2.imread(str(folder / f"{name}.jpg"))
            h, w = img.shape[:2]
            for size, tail in [(320, "")] if suffix else [(640, ""), (192, "-small")]:
                frame = cv2.resize(img, (size, round(h * size / w)), interpolation=cv2.INTER_AREA)
                if not cv2.imwrite(
                    str(folder / f"{name}{tail}.webp"), frame, [cv2.IMWRITE_WEBP_QUALITY, 78]
                ):
                    raise OSError(f"Cannot save thumbnail for {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("take", type=Path)
    parser.add_argument("dest", type=Path)
    parser.add_argument("--stages", nargs="+", choices=range(1, 15), type=int, default=range(1, 15))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--site-only", action="store_true")
    mode.add_argument("--compact-only", action="store_true")
    args = parser.parse_args()
    if not args.site_only:
        if not args.compact_only:
            export(args.take, args.dest, args.stages)
        lightweight(args.dest, args.stages)
    site(args.take, args.dest)


if __name__ == "__main__":
    main()
