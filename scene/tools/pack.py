"""Convert the five pinned Xiaomi COLLADA visuals to the offline scene format."""

import argparse
import hashlib
import json
import struct
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import numpy as np

# cyberdog_description/meshes at the revision documented in the accompanying NOTICE
DIGESTS = {
    "body": "a87a54995f7c3ded0f90b3de826d42625cace93943cd32d884b5c4ae164bdc0f",
    "abad": "f6b648981af2ec9919bc1d9f531b4c13931d0672878e7ddb82b6db4932b9939e",
    "hip": "4e6d6f8ede1061658d54e71c9b3cbf89412fb276aabc61db04f00e7d5e7ad2fa",
    "hip_mirror": "24ad94041e2348c63f4e7955841c1dc877250831e97b18c353f50b30399b83ba",
    "knee": "d06c111031a71312a398393b5e96cb0ee1b4a9a60213dd292055cbb3ce636346",
}


def shade_shell(points, source, crease):
    """Rebuild angle-weighted normals to remove black patches across CAD creases."""
    tri = points.reshape(-1, 3, 3)
    a = np.roll(tri, 1, axis=1) - tri
    b = np.roll(tri, 2, axis=1) - tri
    cross = np.cross(b, a)
    norms = np.linalg.norm(cross, axis=2)
    angles = np.arctan2(norms, (a * b).sum(axis=2)).ravel()
    unit = (cross / np.maximum(norms[:, :, None], 1e-14)).reshape(-1, 3)
    _, indices, counts = np.unique(
        np.rint(points * 1e5), axis=0, return_inverse=True, return_counts=True
    )
    order = np.argsort(indices.ravel())
    first = np.cumsum(counts) - counts
    forward = unit[order]
    weighted = np.zeros_like(unit)
    # Process all vertex fans of a given size together. Avoid joining sharp facets.
    for size in np.unique(counts):
        ids = first[counts == size, None] + np.arange(size)
        vec = forward[ids]
        weights = (vec @ vec.transpose(0, 2, 1)) > np.cos(np.deg2rad(crease))
        weighted[order[ids]] = weights @ (vec * angles[order[ids], None])
    length = np.linalg.norm(weighted, axis=1, keepdims=True)
    return np.where(length > 1e-7, weighted / np.maximum(length, 1e-7), source)


def keep_structure(link, points, groups):
    """The exterior comes from the matching STEP drawing, once per part."""

    def keep(i, condition):
        g = groups[i].reshape(-1, 3, 2)
        tri = points[g[:, :, 0]] * 1000
        groups[i] = g[condition(tri)].reshape(-1, 2)

    if link == "body":
        # Outer and inner skins, grille, original faceted visor and ears.
        # Keep the separate tail lip and rear support behind the side plates.
        keep(
            11,
            lambda p: (
                (p[:, :, 0].max(1) < -94) & ((p[:, :, 2].min(1) > 70) | (p[:, :, 2].max(1) < 66))
            ),
        )
        for i in (12, 14, 15, 16, 17, 18, 19, 21):
            groups[i] = groups[i][:0]
        # Small obsolete lens mount in the visor.
        keep(0, lambda p: p[:, :, 0].min(1) < 250)
    elif link in ("hip", "hip_mirror"):
        # The motor cap shares a material slot with the upper leg shell.
        keep(2, lambda p: np.abs(p[:, :, 1]).min(1) > 50)
        for i in (9, 10):
            groups[i] = groups[i][:0]


def convert(path):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != DIGESTS[path.stem]:
        raise ValueError(f"{path} does not match the documented source revision")
    root = ET.fromstring(raw)
    for node in root.iter():
        node.tag = node.tag.split("}")[-1]
    transform = np.fromstring(root.findtext(".//matrix"), sep=" ").reshape(4, 4)
    sources = list(root.iter("source"))

    def vectors(i):
        a = np.fromstring(sources[i].findtext("float_array"), sep=" ").reshape(-1, 3)
        return a @ transform[:3, :3].T

    points = vectors(0) + transform[:3, 3]
    normals = vectors(1)
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    groups = []
    for block in root.iter("triangles"):
        inputs = block.findall("input")
        columns = {a.get("semantic"): int(a.get("offset")) for a in inputs}
        indices = np.fromstring(block.findtext("p"), sep=" ", dtype=int)
        groups.append(indices.reshape(-1, len(inputs))[:, [columns["VERTEX"], columns["NORMAL"]]])
    keep_structure(path.stem, points, groups)
    vertices, directions = np.concatenate(groups).T
    # ROS (forward, left, up) -> Three.js (forward, up, right).
    basis = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])
    positions = np.rint((points[vertices] @ basis) * 100000)
    if np.max(np.abs(positions)) > 32767:
        raise ValueError(f"{path} outside quantization range")
    adjusted = normals[directions]
    if path.stem == "body":
        offset = 0
        limits = {0: 44, 1: 42, 11: 12, 12: 31, 14: 55, 15: 40, 17: 34, 18: 25, 21: 31}
        for i, g in enumerate(groups):
            s = slice(offset, offset + len(g))
            if i in limits and len(g):
                adjusted[s] = shade_shell(points[vertices[s]], adjusted[s], limits[i])
            offset += len(g)
    shading = np.rint((adjusted @ basis) * 127)
    return [len(g) for g in groups], positions.astype("<i2").tobytes() + shading.astype(
        "i1"
    ).tobytes()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "directory", type=Path, help="Original cyberdog_description/meshes directory"
    )
    args = parser.parse_args()
    blocks = bytearray()
    lengths = {}
    for name in DIGESTS:
        lengths[name], data = convert(args.directory / (name + ".dae"))
        blocks.extend(data)
        if len(blocks) % 2:
            blocks.append(0)
    header = json.dumps(lengths, separators=(",", ":")).encode("ascii")
    if len(header) % 2:
        header += b" "
    blob = zlib.compress(struct.pack("<I", len(header)) + header + blocks, 9)
    output = Path(__file__).resolve().parents[1] / "assets/cyberdog2/visuals.bin"
    output.write_bytes(blob)
    print(f"{len(lengths)} meshes, {len(blob):,} compressed bytes")


if __name__ == "__main__":
    main()
