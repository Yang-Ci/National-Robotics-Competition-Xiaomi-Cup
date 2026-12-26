"""Build the CyberDog 2 exterior from MiRoboticsLab's licensed STEP files.

Optional authoring tool. The viewer itself only needs the packed, converted data.
"""

import argparse
import hashlib
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

# MiRoboticsLab/Cyberdog_MD f8de5c2d4266e8494817ff06fae2f7a8be24bc8f
BLOBS = {
    "Cyberdog2-back-cover-1.stp": "70290da8d69550aa48aa5fe51745c511044316dd",
    "Cyberdog2-back-cover-2.stp": "8ef9cb708e523ba7f5f5291a64616c66ba045a61",
    "Cyberdog2-chest-cover.stp": "f4ce1bc9b506c6a1a919a9b49043479a458c3fb1",
    "Cyberdog2-frame-tail.stp": "9e9e943234f87d83319ef64db294c734b5a79aa3",
    "Cyberdog2-leg-cover-left.stp": "329f0552767ca95410e33369037fe8fa32d53c4f",
    "Cyberdog2-leg-cover-right.stp": "63d69a1286a3a562e1a64b7d78f9632d0b18ecaf",
    "Cyberdog2-mid-cover.stp": "d94ed8e93ee212f73b5843908659936559a29d76",
    "Cyberdog2-side-cover-left.stp": "d5c2f559e8122fc271f6fe48834f8a3d8100f91e",
    "Cyberdog2-side-cover-right.stp": "6997c990987c2f5148a436f46294e12982c4936f",
}


def explore(shape, kind):
    items = TopExp_Explorer(shape, kind)
    while items.More():
        yield items.Current()
        items.Next()


def tessellate(path):
    source = path.read_bytes()
    blob = hashlib.sha1(f"blob {len(source)}\0".encode() + source).hexdigest()
    if blob != BLOBS[path.name]:
        raise ValueError(f"Unexpected upstream revision for {path.name}")
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        raise ValueError(path)
    reader.TransferRoots()
    solids = list(explore(reader.OneShape(), TopAbs_SOLID))
    points = []
    normals = []
    triangles = []
    faces = []
    for solid in solids:
        BRepMesh_IncrementalMesh(solid, 0.048, False, 0.23, False)
        for j, item in enumerate(explore(solid, TopAbs_FACE)):
            face = TopoDS.Face_s(item)
            loc = TopLoc_Location()
            mesh = BRep_Tool.Triangulation_s(face, loc)
            if mesh is None:
                continue
            transform = loc.Transformation()
            BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, mesh)
            reverse = face.Orientation() == TopAbs_REVERSED
            start = len(points) - 1
            for i in range(1, mesh.NbNodes() + 1):
                points.append(mesh.Node(i).Transformed(transform).Coord())
                n = mesh.Normal(i).Transformed(transform)
                if reverse:
                    n.Reverse()
                normals.append(n.Coord())
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(i).Get()
                if reverse:
                    b, c = c, b
                triangles.append((a + start, b + start, c + start))
                faces.append(j)
    points = np.array(points, dtype=float)
    normals = np.array(normals, dtype=float)
    indices = np.array(triangles, dtype=np.int32)
    print(
        path.stem,
        len(points),
        len(indices),
        points.min(0).round(3),
        points.max(0).round(3),
        flush=True,
    )
    return {
        "points": points,
        "normals": normals,
        "indices": indices,
        "faces": np.array(faces, dtype=np.int32),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--only")
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for key in sorted(
        BLOBS, key=lambda key: ("leg" not in key, "chest" not in key, "side" not in key, key)
    ):
        path = args.directory / key
        target = args.output / (path.stem[10:] + ".npz")
        if args.only and args.only not in path.stem:
            continue
        if target.exists() or not path.exists():
            continue
        data = tessellate(path)
        np.savez(target, **data)
