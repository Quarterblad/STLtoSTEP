"""Verify the example STEP files with Open CASCADE (OCP)."""

import argparse
from collections import Counter
from pathlib import Path

from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp
from OCP.TopTools import TopTools_IndexedMapOfShape
from OCP.TopoDS import TopoDS


EXPECTED = {
    "subdivided-cube-mesh": {"Plane": 192},
    "subdivided-cube-cad": {"Plane": 6},
    "rounded-block": {"Plane": 6, "Cylinder": 4},
    "conical-chamfer": {"Plane": 2, "Cylinder": 2, "Cone": 1},
    "elliptical-fillet": {"Plane": 2, "SurfaceOfRevolution": 1},
}


def subshapes(shape, kind):
    shapes = TopTools_IndexedMapOfShape()
    TopExp.MapShapes_s(shape, kind, shapes)
    return [shapes.FindKey(i) for i in range(1, shapes.Extent() + 1)]


def check(path, expected):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or reader.TransferRoots() == 0:
        raise RuntimeError(f"STEP import failed for {path}")
    shape = reader.OneShape()
    solids = subshapes(shape, TopAbs_SOLID)
    shells = subshapes(shape, TopAbs_SHELL)
    if len(solids) != 1 or len(shells) != 1 or not shells[0].Closed():
        raise RuntimeError(f"Expected one closed solid in {path}")
    if not BRepCheck_Analyzer(shape).IsValid():
        raise RuntimeError(f"Invalid B-rep in {path}")
    surfaces = Counter()
    for face in subshapes(shape, TopAbs_FACE):
        surface = BRepAdaptor_Surface(TopoDS.Face_s(face))
        kind = surface.GetType().name.split("GeomAbs_", 1)[-1]
        surfaces[kind] += 1
    if surfaces != expected:
        raise RuntimeError(f"{path}: expected {expected}, found {dict(surfaces)}")
    print(f"{path.name}: one valid closed solid, {dict(surfaces)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path, default=Path(__file__).parent / "results")
    args = parser.parse_args()
    for name, surfaces in EXPECTED.items():
        check(args.directory / f"{name}.step", surfaces)


if __name__ == "__main__":
    main()
