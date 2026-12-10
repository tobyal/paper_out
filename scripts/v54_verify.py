"""Independently validate each V5.4 command and rebind reused V5.3 geometry evidence."""

import argparse
import multiprocessing as mp
import time

import numpy as np
import v54_audit
from v5_common import ROOT, clear, load, population, read, sha, write
from v5_containment import ContainmentScene
from v42_audit import audit as arm_audit
from v54_geometry import OUT as STUDY
from v54_geometry import V53, Geometry, history, interpolate, model_tool

from industrial_cppflow.geometry import angular_distance, tool_poses

OUT = STUDY


def degrees(a, b):
    return np.rad2deg(angular_distance(a, b))


def same_arm(base, x, identity):
    g = read(base / "verified.json")
    assert g["passed"] and g["command_sha256"] == identity
    for tag, states in [("coarse", x["q"][x["node_indices"]]), ("dense", x["q"])]:
        p = base / tag
        s = read(p / "summary.json")
        q = load(p / "queries.npz")
        assert sha(p / "queries.npz") == s["query_sha256"] == g["results"][tag]["query_sha256"]
        assert s["unresolved_leaves"] == 0 and clear(s) and not q["intersection"].any()
        assert np.array_equal(q["q"][q["node"]], states)
        i = read(base / (tag + "_inclusion") / "summary.json")
        assert i["passed"] and i["identity"]["query_sha256"] == s["query_sha256"]
    return g["results"]


def verify(t, distance, entry):
    p = ROOT / entry["command"]
    digest = sha(p)
    assert digest == entry["digest"]
    folder = OUT / "verified" / t / entry["key"]
    frozen = folder / "result.json"
    if frozen.exists():
        assert read(frozen)["digest"] == digest
        return t, entry["key"], "cached"
    folder.mkdir(parents=True, exist_ok=True)
    orig = entries[t]
    x = load(p)
    src = manifest[t]
    target = ROOT / src["target"]
    assert sha(target) == src["target_sha256"] == str(x["source_target_sha256"])
    data = load(target)
    ref = tool_poses(data["target"], data["T_F_TCP"])
    target_tcp = x["nominal_tcp_target"]
    ref_dense = np.array([interpolate(ref, int(j), alpha) for j, alpha in x["sample_mapping"]])
    expected = x.get("original_tcp_target", target_tcp)
    assert np.max(abs(ref_dense[:, :3] - expected[:, :3])) < 1e-9
    assert max(degrees(ref_dense[:, 3:], expected[:, 3:])) < 1e-5
    assert np.array_equal(x["T_C_B0"], data["T_C_B0"]) and np.array_equal(x["T_C_O"], data["T_C_O"])
    assert np.max(np.linalg.norm(target_tcp[:, :3] - ref_dense[:, :3], axis=1)) < 1e-9
    assert np.allclose(
        x["T_F_TCP"], model_tool(orig["config"].split("_")[-1], distance), rtol=0, atol=1e-12
    )
    robot = geo.scene.robot
    q = x["q"]
    coarse = q[x["node_indices"]]
    limits = robot.limits.copy()
    limits[0] = data["rail_limits_m"]
    tcp = tool_poses(robot.fk(q), x["T_F_TCP"])
    error = np.linalg.norm(tcp[:, :3] - target_tcp[:, :3], axis=1) * 1000
    rotation = degrees(tcp[:, 3:], target_tcp[:, 3:])
    continuity = np.all(abs(np.diff(q, axis=0)) <= np.r_[0.002, np.repeat(np.deg2rad(0.5), 6)]) and np.all(
        abs(np.diff(coarse, axis=0)) <= np.r_[0.020, np.repeat(np.deg2rad(7.0), 6)]
    )
    if not (
        np.all((q >= limits[:, 0]) & (q <= limits[:, 1]))
        and continuity
        and error.max() <= 0.1
        and rotation.max() <= 0.1
    ):
        raise ValueError("Saved path violates kinematic acceptance", t, entry["key"])
    if digest == orig["reference_sha256"]:
        old = V53 / "uniform/validation" / orig["config"] / t
        arms = same_arm(old, x, digest)
        gun_old = read(old / "gun.json")
        assert gun_old["command_sha256"] == digest and gun_old["states"] == len(q)
        new_self = STUDY / "baseline_self" / t
        own = read(new_self / "result.json")
        assert own["command_sha256"] == digest and sha(new_self / "queries.npz") == own["queries_sha256"]
        result = dict(
            gun_mm=gun_old["lower_mm"],
            gun_min_mm=gun_old["sample_min_mm"],
            gun_hits=int(gun_old["source_hits"] + gun_old["lod_hits"]),
            gun_unresolved=gun_old["unresolved"],
            gun_self_mm=min(own["lower_mm"]),
            gun_self_pass=own["passed"],
            gun_self_hits=sum(own["hit_queries"]),
            reused_arm=True,
        )
    else:
        geo.base(x["T_C_B0"])
        g, samples = v54_audit.audit(x)
        np.savez_compressed(folder / "gun_queries.npz", samples=samples)
        write(folder / "gun.json", g)
        result = dict(
            gun_mm=min(g["lower_mm"][:6]),
            gun_min_mm=min(g["sample_min_mm"][:6]),
            gun_hits=sum(g["hit_queries"][:6]),
            gun_unresolved=g["unresolved"],
            gun_self_mm=min(g["lower_mm"][6:]),
            gun_self_hits=sum(g["hit_queries"][6:]),
            gun_self_pass=not any(g["hit_queries"][6:]) and min(g["lower_mm"][6:]) > 0,
            reused_arm=False,
        )
        arms = {}
        for label, states in [("coarse", coarse), ("dense", q)]:
            output = folder / label
            path = folder / (label + ".npz")
            if not path.exists():
                np.savez_compressed(path, q=states, T_C_B0=x["T_C_B0"])
            a = arm_audit(
                geo.scene,
                load(path),
                output,
                dict(
                    key=f"{t}_{entry['key']}_{label}",
                    path=path.relative_to(ROOT).as_posix(),
                    sha256=sha(path),
                    audit_code_sha256=sha(ROOT / "scripts/v42_audit.py"),
                ),
            )
            arm_ok = clear(a) and a["unresolved_leaves"] == 0
            inside = inc.audit(output, folder / (label + "_inclusion"))["passed"] if arm_ok else False
            arms[label] = dict(
                passed=bool(arm_ok and inside),
                lower_mm={k: r["interval_lower_mm"] for k, r in a["results"].items()},
                query_sha256=a["query_sha256"],
            )
    result.update(
        entry,
        task=t,
        distance_mm=distance,
        body_pass=all(a["passed"] for a in arms.values()),
        mount_pass=mount["passed"],
        arms=arms,
        samples=len(q),
        planned_tcp_error_mm=float(error.max()),
        planned_tcp_error_deg=float(rotation.max()),
        original_pose_delta_deg=float(degrees(target_tcp[:, 3:], expected[:, 3:]).max()),
    )
    result["gun_surface_free"] = result["gun_hits"] == 0 and result["gun_mm"] > 0
    result["gun_margin_pass"] = (
        result["gun_surface_free"] and result["gun_mm"] > 20 and result["gun_unresolved"] == 0
    )
    write(frozen, result)
    return (
        t,
        entry["key"],
        {k: result[k] for k in ["body_pass", "gun_surface_free", "gun_margin_pass", "gun_self_pass"]},
    )


def main():
    global geo, inc, entries, manifest, mount, OUT
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers", type=int, default=17)
    parser.add_argument("--shards", type=int, default=6)
    parser.add_argument("--nominal", action="store_true")
    args = parser.parse_args()
    entries = history()
    manifest = {r["task"]: r for r in population()}
    mount = read(STUDY / "mount_detail.json")
    if args.nominal:
        OUT = STUDY / "nominal"
    geo = Geometry()
    inc = ContainmentScene()
    v54_audit.geometry = geo
    seen = set()
    jobs = {}
    with mp.get_context("fork").Pool(args.workers) as pool:
        while True:
            done = all((OUT / f"plan_done_{i}.json").exists() for i in range(args.shards))
            if not args.nominal:
                done = done and (STUDY / "door_repair_done.json").exists()
            for p in sorted((OUT / "attempts").glob("*/available.json")):
                group = read(p)
                t = group["task"]
                for e in group["commands"]:
                    key = (t, e["key"])
                    if key not in seen:
                        seen.add(key)
                        jobs[key] = pool.apply_async(verify, (t, group["distance_mm"], e))
            for key in list(jobs):
                if jobs[key].ready():
                    print("VERIFIED", *jobs.pop(key).get(), flush=True)
            if done and not jobs:
                break
            time.sleep(3)
    write(OUT / "verify_done.json", dict(commands=len(seen)))


if __name__ == "__main__":
    main()
