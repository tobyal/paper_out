"""Use one immutable FCL mesh cache per forked worker pool for common-tool regression."""

import argparse
import multiprocessing as mp
import time

import fcl
import numpy as np
import trimesh
from paper_collision_fcl_audit import bvh
from v5_common import ROOT, load, population, read, sha, write
from v53_verify import AuditScene, ContainmentScene, verify_one

OUT = ROOT / "results/v53/uniform"


def gun_check(q, base):
    scene.base(base)
    values = []
    unresolved = 0

    def query(s):
        G = scene.robot.transforms(s)[0]["flange"] @ registration
        gun.setTransform(fcl.Transform(G[:3, :3], G[:3, 3]))
        ds = []
        for other in scene.cars + scene.lods:
            hit = fcl.collide(gun, other, scene.creq, fcl.CollisionResult())
            d = 0.0 if hit else fcl.distance(gun, other, scene.dreq, fcl.DistanceResult())
            assert np.isfinite(d) and d >= 0
            ds.append(d)
        values.append(ds)
        return min(ds)

    def lower(a, b, x, y, depth):
        nonlocal unresolved
        d = min(x, y)
        bound = (np.abs(b - a) @ reach) * 0.5
        lb = max(0.0, d - bound - 1e-9)
        if d <= 0 or lb > 0.020 or (d <= 0.020 and lb > 0):
            return lb
        if depth >= 12:
            unresolved += 1
            return lb
        mid = 0.5 * (a + b)
        z = query(mid)
        return min(lower(a, mid, x, z, depth + 1), lower(mid, b, z, y, depth + 1))

    ds = [query(s) for s in q]
    lbs = [lower(a, b, x, y, 0) for a, b, x, y in zip(q, q[1:], ds, ds[1:])]
    arr = np.array(values)
    return dict(
        queries=len(arr),
        states=len(q),
        source_hits=int((arr[:, :3].min(1) <= 0).sum()),
        lod_hits=int((arr[:, 3:].min(1) <= 0).sum()),
        sample_min_mm=float(1000 * arr.min()),
        lower_mm=float(1000 * min(lbs, default=min(ds))),
        unresolved=unresolved,
    )


def process(path):
    key = path.parent.parent.name
    t = path.parent.name
    folder = OUT / "validation" / key / t
    verify_one(path, OUT, rows, scene, inc)
    command = load(path.parent / "command.npz")
    g = gun_check(command["q"], command["T_C_B0"])
    g["command_sha256"] = sha(path.parent / "command.npz")
    write(folder / "gun.json", g)
    return (key, t)


def baseline_check(entry):
    # Same assembled tool on the historical flange paths. This is a retrospective diagnostic.
    file = ROOT / entry["reference"]
    out = OUT.parent / "gun_baseline" / (entry["task"] + ".json")
    assert sha(file) == entry["reference_sha256"]
    if out.exists():
        assert read(out)["command_sha256"] == entry["reference_sha256"]
    else:
        command = load(file)
        result = gun_check(command["q"], command["T_C_B0"])
        result["command_sha256"] = entry["reference_sha256"]
        write(out, result)
    return entry["task"]


def prepare_gun():
    global scene, gun, registration, reach
    reg = read(ROOT / "results/v53/gun/registration.json")
    registration = np.array(reg["flange_to_cad"])
    p = next((ROOT / "data/raw/涂装工站").glob("*F2.obj"))
    assert sha(p) == reg["sha256"]
    mesh = trimesh.load_mesh(p, process=False)
    v = np.asarray(mesh.vertices) * 0.001
    gun = fcl.CollisionObject(bvh(v, np.asarray(mesh.faces, dtype=np.int32)))
    scene = AuditScene()
    joints = scene.robot.joints
    offset = joints[-1][2] @ registration
    radius = np.linalg.norm(v @ offset[:3, :3].T + offset[:3, 3], axis=1).max()
    reach = np.array(
        [1.0]
        + [radius + sum(np.linalg.norm(joints[k][2][:3, 3]) for k in range(j + 1, 7)) for j in range(1, 7)]
    )


def main():
    global inc, rows
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", action="store_true")
    args = parser.parse_args()
    prepare_gun()
    if args.baseline:
        entries = read(OUT.parent / "baseline_queue.json")["tasks"]
        with mp.get_context("fork").Pool(5) as pool:
            for task in pool.imap_unordered(baseline_check, entries):
                print("BASELINE GUN", task, flush=True)
        return
    rows = {r["task"]: r for r in population()}
    inc = ContainmentScene()
    jobs = {}
    queued = set()
    with mp.get_context("fork").Pool(14) as pool:
        while True:
            done = all((OUT / f"plan_done_{i}.json").exists() for i in range(4))
            for path in sorted((OUT / "plan").glob("*/*/result.json")):
                if path in queued or not read(path)["geometry_precheck"]:
                    continue
                queued.add(path)
                folder = OUT / "validation" / path.parent.parent.name / path.parent.name
                if (folder / "gun.json").exists():
                    continue
                jobs[path] = pool.apply_async(process, (path,))
            for p in list(jobs):
                if jobs[p].ready():
                    print("CHECKED", jobs.pop(p).get(), flush=True)
            if done and not jobs:
                break
            time.sleep(3)
    write(OUT / "verified_shard_0.json", dict(complete=True, paths=len(queued)))


if __name__ == "__main__":
    main()
