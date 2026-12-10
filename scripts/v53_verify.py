"""Independent FCL/containment and original RAPID TCP reference checks, per command identity."""

import argparse
import hashlib
import time

import numpy as np
from v5_common import ROOT, clear, load, population, read, sha, write
from v5_containment import ContainmentScene
from v42_audit import AuditScene, audit

from industrial_cppflow.geometry import angular_distance, slerp, tool_poses

OUT = ROOT / "results/v53"


def verify_one(f, OUT, rows, scene, inc):
    task = f.parent.name
    key = f.parent.parent.name
    run = read(f)
    folder = OUT / "validation" / key / task
    done = folder / "verified.json"
    if done.exists() or not run["geometry_precheck"]:
        return
    folder.mkdir(parents=True, exist_ok=True)
    file = f.parent / "command.npz"
    d = load(file)
    row = rows[task]
    org = load(ROOT / row["target"])
    assert sha(file) == run["command_sha256"] and sha(ROOT / row["target"]) == row["target_sha256"] == str(
        d["source_target_sha256"]
    )
    assert np.array_equal(org["T_C_B0"], d["T_C_B0"]) and np.array_equal(org["T_C_O"], d["T_C_O"])
    assert np.array_equal(d["T_F_TCP"], np.asarray(read(OUT / "design.json")["configurations"][key]))
    ref = tool_poses(org["target"], org["T_F_TCP"])
    exp = []
    for j, t in d["sample_mapping"]:
        j = int(j)
        exp.append(np.r_[ref[j, :3] * (1 - t) + ref[j + 1, :3] * t, slerp(ref[j, 3:], ref[j + 1, 3:], t)])
    exp = np.array(exp)
    assert (
        np.max(np.abs(exp[:, :3] - d["nominal_tcp_target"][:, :3])) < 1e-10
        and np.max(angular_distance(exp[:, 3:], d["nominal_tcp_target"][:, 3:])) < 1e-7
    )
    fk = tool_poses(scene.robot.fk(d["q"]), d["T_F_TCP"])
    lim = scene.robot.limits.copy()
    lim[0] = org["rail_limits_m"]
    assert (
        np.all((d["q"] >= lim[:, 0]) & (d["q"] <= lim[:, 1]))
        and np.max(np.linalg.norm(fk[:, :3] - exp[:, :3], axis=1)) <= 0.0001
        and np.max(np.rad2deg(angular_distance(fk[:, 3:], exp[:, 3:]))) <= 0.1
    )
    assert np.all(abs(np.diff(d["q"], axis=0)) <= np.r_[0.002, np.repeat(np.deg2rad(0.5), 6)]) and np.all(
        abs(np.diff(d["q"][d["node_indices"]], axis=0)) <= np.r_[0.020, np.repeat(np.deg2rad(7.0), 6)]
    )
    coarse = folder / "coarse.npz"
    if not coarse.exists():
        np.savez_compressed(coarse, q=d["q"][d["node_indices"]], T_C_B0=d["T_C_B0"])
    results = {}
    for tag, path in [("coarse", coarse), ("dense", file)]:
        s = audit(
            scene,
            load(path),
            folder / tag,
            dict(
                key=task + "_" + tag,
                path=str(path.relative_to(ROOT)),
                sha256=sha(path),
                audit_code_sha256=sha(ROOT / "scripts/v42_audit.py"),
            ),
        )
        ok = clear(s) and s["unresolved_leaves"] == 0
        inclusion = inc.audit(folder / tag, folder / (tag + "_inclusion"))["passed"] if ok else False
        results[tag] = dict(
            passed=bool(ok and inclusion),
            clear=ok,
            containment=inclusion,
            queries=s["queries"],
            lower_mm={k: v["interval_lower_mm"] for k, v in s["results"].items()},
            query_sha256=s["query_sha256"],
        )
    write(
        done,
        dict(
            task=task,
            config=key,
            results=results,
            passed=all(r["passed"] for r in results.values()),
            command=str(file.relative_to(ROOT)),
            command_sha256=sha(file),
            states=len(d["q"]),
        ),
    )
    print("VERIFIED", key, task, flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("shard", type=int)
    p.add_argument("count", type=int)
    p.add_argument("--cad", action="store_true")
    p.add_argument("--roll", action="store_true")
    a = p.parse_args()
    OUT = ROOT / "results/v53" / ("roll" if a.roll else "cad" if a.cad else "")
    rows = {r["task"]: r for r in population()}
    scene = AuditScene()
    inc = ContainmentScene()
    while True:
        finished = all(
            (OUT / ("planned_" + k + ".json")).exists() for k in (["75"] if a.roll else ["45", "75"])
        )
        for f in sorted((OUT / "plan").glob("*/*/result.json")):
            task = f.parent.name
            key = f.parent.parent.name
            if int(hashlib.sha256((key + task).encode()).hexdigest()[:8], 16) % a.count != a.shard:
                continue
            verify_one(f, OUT, rows, scene, inc)
        if finished:
            break
        time.sleep(2)
    write(OUT / f"verified_shard_{a.shard}.json", dict(complete=True, count=a.count))


if __name__ == "__main__":
    main()
