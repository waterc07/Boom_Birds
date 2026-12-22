"""STEP (mm) to raw face triangles and unit-density integrals per solid."""
from pathlib import Path
import argparse
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.TopLoc import TopLoc_Location


def explore(shape, kind):
    e = TopExp_Explorer(shape, kind)
    while e.More():
        yield e.Current()
        e.Next()


def convert(src, out):
    reader = STEPControl_Reader()
    if reader.ReadFile(str(src)) != IFSelect_RetDone or not reader.TransferRoots():
        raise ValueError(src)
    shape = reader.OneShape()
    print("STEP loaded", flush=True)
    BRepMesh_IncrementalMesh(shape, 0.04, False, 0.24, True)
    records, triangles, counts = [], [], []
    for solid in explore(shape, TopAbs_SOLID):
        p = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, p)
        im = p.MatrixOfInertia()
        records.append([p.Mass(), *p.CentreOfMass().Coord(),
                        *(im.Value(i,j) for i in (1,2,3) for j in (1,2,3))])
        meshes = []
        for f in explore(solid, TopAbs_FACE):
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(TopoDS.Face_s(f), loc)
            if tri is None:
                raise ValueError("missing face mesh")
            tr = loc.Transformation()
            v = np.array([tri.Node(i+1).Transformed(tr).Coord() for i in range(tri.NbNodes())])
            ix = np.array([tri.Triangle(i+1).Get() for i in range(tri.NbTriangles())], dtype=int)
            if len(ix):
                meshes.append(v[(ix[:, ::-1] if f.Orientation()==TopAbs_REVERSED else ix)-1])
        mesh = np.concatenate(meshes)
        triangles.append(mesh)
        counts.append(len(mesh))
    np.savez_compressed(out, props=records, triangles=np.concatenate(triangles), counts=counts)
    print(len(records),sum(counts),np.sum(records,axis=0)[:1])


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("step", type=Path)
    a.add_argument("out", type=Path)
    args = a.parse_args()
    convert(args.step, args.out)
