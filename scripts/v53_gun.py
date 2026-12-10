"""Additional whole-gun surface-intersection diagnostic under the relative CAD registration."""

import csv
import time

import fcl
import numpy as np
import trimesh
from paper_collision_fcl_audit import bvh
from v5_common import ROOT, load, read, sha, write
from v42_audit import AuditScene

ROOT53 = ROOT / "results/v53"


def main():
    design = read(ROOT53 / "cad/design.json")
    h0 = design["geometry"][0]
    tf = np.eye(4)
    tf[:3, :3] = np.asarray(h0["basis"]).T
    tf[:3, 3] = np.array([0.0, 0.0, 0.59]) - tf[:3, :3] @ np.asarray(h0["apex_mm"]) * 0.001
    src = next((ROOT / "data/raw/涂装工站").glob("*F2.obj"))
    assert sha(src) == read(ROOT / "results/v52/tool_evidence.json")["tool_obj_sha256"]
    mesh = trimesh.load_mesh(src, process=False)
    verts = np.asarray(mesh.vertices)
    assert mesh.faces.shape[1] == 3
    checks = []
    for h in design["geometry"]:
        dist = np.linalg.norm(verts - h["apex_mm"], axis=1)
        projection = (verts[dist < 6] - h["apex_mm"]) @ h["outward"]
        checks.append(
            dict(
                head=h["label"],
                nearest_obj_vertex_mm=float(dist.min()),
                max_local_axial_projection_mm=float(projection.max()),
            )
        )
    write(
        ROOT53 / "gun/registration.json",
        dict(sha256=sha(src), flange_to_cad=tf.tolist(), vertex_checks=checks, faces=len(mesh.faces)),
    )
    obj = fcl.CollisionObject(bvh(verts * 0.001, np.asarray(mesh.faces, dtype=np.int32)))
    scene = AuditScene()
    tools = {
        r["task"]: r["tool"].split("_")[1]
        for r in csv.DictReader((ROOT / "results/aggregate/v52/tool_mapping.csv").open())
    }

    def check(p, key, t):
        out = ROOT53 / "gun" / key / (t + ".json")
        if out.exists():
            return
        a = load(p)
        scene.base(a["T_C_B0"])
        hits = []
        start = time.perf_counter()
        for i, q in enumerate(a["q"]):
            F = scene.robot.transforms(q)[0]["flange"] @ tf
            obj.setTransform(fcl.Transform(F[:3, :3], F[:3, 3]))
            hs = [
                int(fcl.collide(obj, x, scene.creq, fcl.CollisionResult()) > 0)
                for x in scene.cars + scene.lods
            ]
            if any(hs):
                hits.append([i, *hs])
        write(
            out,
            dict(
                task=t,
                config=key,
                command_sha256=sha(p),
                states=len(a["q"]),
                hits=hits,
                source_states=sum(any(h[1:4]) for h in hits),
                lod_states=sum(any(h[4:]) for h in hits),
                seconds=time.perf_counter() - start,
            ),
        )
        print(key, t, len(a["q"]), len(hits), flush=True)

    for r in read(ROOT53 / "baseline_queue.json")["tasks"]:
        t = r["task"]
        if tools[t] == "0":
            check(ROOT / r["reference"], "base", t)
    for p in sorted((ROOT53 / "cad/plan").glob("*/*/command.npz")):
        check(p, p.parent.parent.name, p.parent.name)
    while True:
        complete = (ROOT53 / "roll/planned_75.json").exists()
        for r in sorted((ROOT53 / "roll/plan").glob("*/*/result.json")):
            if read(r)["geometry_precheck"]:
                check(r.parent / "command.npz", r.parent.parent.name, r.parent.name)
        if complete:
            break
        time.sleep(4)
    write(ROOT53 / "gun/completed.json", dict(complete=True))


if __name__ == "__main__":
    main()
