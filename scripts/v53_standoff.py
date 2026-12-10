"""Rigid whole-gun screen at every original process node, independent of IK and rail."""

import csv

import fcl
import numpy as np
import trimesh
from paper_collision_fcl_audit import bvh
from v5_common import ROOT, load, population, read, sha, write
from v42_audit import AuditScene

from industrial_cppflow.geometry import pose_matrix

OUT = ROOT / "results/v53"


def main():
    reg = read(OUT / "gun/registration.json")
    tf = np.array(reg["flange_to_cad"])
    C = read(OUT / "cad/design.json")["configurations"]
    tools = {
        r["task"]: r["tool"].split("_")[1]
        for r in csv.DictReader((ROOT / "results/aggregate/v52/tool_mapping.csv").open())
    }
    src = next((ROOT / "data/raw/涂装工站").glob("*F2.obj"))
    assert sha(src) == reg["sha256"]
    mesh = trimesh.load_mesh(src, process=False)
    obj = fcl.CollisionObject(
        bvh(np.asarray(mesh.vertices) * 0.001, np.asarray(mesh.faces, dtype=np.int32))
    )
    scene = AuditScene()
    offsets = [0, 10, 20, 30, 40, 50, 60, 80]
    for row in population():
        t = row["task"]
        tool = tools[t]
        dest = OUT / "standoff" / (t + ".json")
        if dest.exists():
            continue
        d = load(ROOT / row["target"])
        scene.base(d["T_C_B0"])
        k = {"0": "base", "45": "relative_45_0", "75": "relative_75_180"}[tool]
        T = np.asarray(C[k])
        targets = np.array([pose_matrix(r) @ d["T_F_TCP"] for r in d["target"]])
        results = []
        for offset in offsets:
            local = T.copy()
            local[:3, 3] += offset / 1000 * T[:3, 2]
            G = targets @ np.linalg.inv(local) @ tf
            hits = []
            for j, F in enumerate(G):
                obj.setTransform(fcl.Transform(F[:3, :3], F[:3, 3]))
                mask = [
                    int(fcl.collide(obj, x, scene.creq, fcl.CollisionResult()) > 0)
                    for x in scene.cars + scene.lods
                ]
                if any(mask):
                    hits.append([j, *mask])
            results.append(dict(offset_mm=offset, nodes=len(targets), hits=hits))
        write(dest, dict(task=t, tool=tool, results=results))
        print(t, [len(x["hits"]) for x in results], flush=True)


if __name__ == "__main__":
    main()
