"""Inspect the repeated distal STEP bodies in their native assembly orientation."""

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from v5_common import ROOT, read, sha, write

OUT = ROOT / "results/v53"


def main():
    ev = read(ROOT / "results/v52/tool_evidence.json")
    p = next((ROOT / "data/raw/涂装工站").glob("*F2.stp"))
    assert sha(p) == ev["tool_step_sha256"]
    ctr = np.array(min(ev["base_circles"], key=lambda x: x["center"][2])["center"])
    reader = STEPControl_Reader()
    reader.ReadFile(str(p))
    reader.TransferRoots()
    it = TopExp_Explorer(reader.OneShape(), TopAbs_FACE)
    rows = []
    idx = 0
    while it.More():
        f = TopoDS.Face_s(it.Current())
        it.Next()
        i = idx
        idx += 1
        if not 480 <= i <= 528:
            continue
        s = BRepAdaptor_Surface(f)
        typ = s.GetType().name.split("_")[-1]
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(f, props)
        r = dict(
            id=i,
            type=typ,
            centroid=(np.array(props.CentreOfMass().Coord()) - ctr).tolist(),
            area=props.Mass(),
        )
        if typ in ["Cylinder", "Sphere", "Torus", "Plane", "Cone"]:
            a = getattr(s, typ)()
            r["center"] = (np.array(a.Location().Coord()) - ctr).tolist()
            if typ != "Sphere":
                r["axis"] = list(a.Axis().Direction().Coord())
            if typ in ["Cylinder", "Sphere"]:
                r["radius"] = a.Radius()
        rows.append(r)
    write(OUT / "step_faces.json", dict(source_sha256=sha(p), faces=rows))
    for r in rows:
        if 490 <= r["id"] <= 524:
            print(
                r["id"],
                r["type"],
                round(r["area"], 3),
                r.get("radius"),
                np.round(r["centroid"], 3),
                np.round(r.get("center", [0]), 3),
            )


if __name__ == "__main__":
    main()
