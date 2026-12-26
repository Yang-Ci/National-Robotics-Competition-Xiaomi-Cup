"""Keep the visible CAD faces, index the vertices and pack them in link coordinates."""

import argparse
import json
import struct
import zlib
from pathlib import Path

import numpy as np
from numba import njit


# Millimetres. The STEP drawing has both lateral assemblies on the positive
# Y side. The parts named "right" are rotated 180 degrees about X.
def register(name, points, normals):
    if name.endswith("right"):
        for v in (points, normals):
            v[:, 1:] *= -1
    if name.startswith("leg-"):
        # Cylinder axis centre for the lower boss in the STEP file, relative
        # to the hip shaft. Move the posed part to the URDF hip's zero frame.
        theta = np.arctan2(0.85833, 0.97608)
        c, s = np.cos(theta), np.sin(theta)
        rot = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
        points -= (164, -136 if name.endswith("right") else 136, 0)
        points = points @ rot
        normals = normals @ rot
    return points, normals


@njit(cache=True)
def first_hits(points, triangles, faces, size):
    """Return the closest CAD face seen through each orthographic pixel."""
    zbuffer = np.full((size, size), -np.inf)
    ids = np.full((size, size), -1, np.int32)
    for j in range(len(triangles)):
        a, b, c = triangles[j]
        x, y, z = points[a]
        u, v, w = points[b]
        p, q, r = points[c]
        det = (u - x) * (q - y) - (p - x) * (v - y)
        if det <= 1e-9:
            continue
        for i in range(int(np.ceil(min(x, u, p))), int(np.floor(max(x, u, p))) + 1):
            for k in range(int(np.ceil(min(y, v, q))), int(np.floor(max(y, v, q))) + 1):
                s = ((i - x) * (q - y) - (k - y) * (p - x)) / det
                t = ((k - y) * (u - x) - (i - x) * (v - y)) / det
                if s < 0 or t < 0 or s + t > 1:
                    continue
                d = z + s * (w - z) + t * (r - z)
                if d > zbuffer[i, k]:
                    zbuffer[i, k] = d
                    ids[i, k] = faces[j]
    return ids


def outer_faces(name, pts, indices, faces):
    # Keep *whole* CAD surfaces even when visible only along a silhouette.
    # This keeps their original seam topology and removes internal mould ribs.
    normal = [0, 0, 1]
    if "side-" in name or name.startswith("leg-"):
        normal = [0, -1 if name.endswith("right") else 1, 0]
    elif "chest" in name:
        normal = [1, 0, 0]
    axis = np.asarray(normal, dtype=float)
    right = np.roll(axis, 1)
    up = np.cross(axis, right)
    size = 1100
    seen = np.zeros(faces.max() + 2, dtype=bool)
    for angle, count in [(0, 1), (45, 6), (83, 10)]:
        for a in np.arange(count) * np.pi * 2 / count:
            v = right * np.cos(a) + up * np.sin(a)
            tilt = np.deg2rad(angle)
            view = axis * np.cos(tilt) + v * np.sin(tilt)
            x = np.cross(axis, v)
            y = np.cross(view, x)
            p = pts @ np.stack([x, y, view]).T
            p -= p.min(0)
            p *= (size - 3) / p[:, :2].max()
            p += 1
            ids = first_hits(p, indices, faces, size)
            seen[ids] = True
    return indices[seen[faces]]


def convert(path):
    name = path.stem
    with np.load(path) as data:
        p, n = register(name, data["points"], data["normals"])
        indices = outer_faces(name, p, data["indices"], data["faces"])
    basis = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    positions = np.rint(p @ basis * 100)
    normals = np.rint(n @ basis * 32767)
    if np.max(np.abs(positions)) > 32767:
        raise ValueError(f"{name} exceeds the position range")
    data = np.hstack((positions, normals)).astype("<i2")
    keys, idx = np.unique(data[indices.ravel()], axis=0, return_inverse=True)
    idx = idx.reshape(-1, 3)
    # Collapsed edges below the 10-micron quantization step.
    idx = idx[np.all(idx != np.roll(idx, 1, axis=1), axis=1)]
    size = "<u2" if len(keys) < 65536 else "<u4"
    print(name, len(keys), len(idx), flush=True)
    return [len(keys), idx.size], keys[:, :3].tobytes() + keys[:, 3:].tobytes() + idx.astype(
        size
    ).tobytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    parts = {}
    buf = bytearray()
    sources = sorted(args.directory.glob("*.npz"))
    expected = {
        "back-cover-1",
        "back-cover-2",
        "chest-cover",
        "frame-tail",
        "leg-cover-left",
        "leg-cover-right",
        "mid-cover",
        "side-cover-left",
        "side-cover-right",
    }
    if {p.stem for p in sources} != expected:
        raise ValueError("Expected exactly the nine CyberDog CAD pieces")
    for path in sources:
        parts[path.stem], block = convert(path)
        buf.extend(block)
        buf.extend(b"\0" * (-len(buf) % 4))
    header = json.dumps(parts, separators=(",", ":")).encode("ascii")
    header += b" " * (-len(header) % 4)
    output = Path(__file__).resolve().parents[1] / ".cache/cad/full.bin"
    output.parent.mkdir(parents=True, exist_ok=True)
    raw = struct.pack("<I", len(header)) + header + buf
    data = zlib.compress(raw, 9)
    output.write_bytes(data)
    print(f"{len(parts)} covers, {len(data):,} compressed bytes")


if __name__ == "__main__":
    main()
