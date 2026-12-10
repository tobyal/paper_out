"""Full source/LOD and whole-gun verification of each saved distance-varying command."""

import argparse
import multiprocessing as mp
import time

import numpy as np
import v54_audit
from scipy.spatial.transform import Rotation
from v5_common import ROOT, clear, load, read, sha, write
from v5_containment import ContainmentScene
from v42_audit import audit as arm_audit
from v54_audit import audit as gun_audit
from v54_geometry import Geometry, interpolate
from v55_model import HARD, OUT, V54, Process, row_data
from v55_search import MODES

from industrial_cppflow.geometry import angular_distance, tool_poses


def sample_vectors(target):
    return Rotation.from_quat(target[:, [4, 5, 6, 3]]).as_matrix()[:, :, 2]


def angle(v, w):
    return np.rad2deg(np.arctan2(np.linalg.norm(np.cross(v, w), axis=1), np.sum(v * w, axis=1)))


def verify(record):
    t, k, mode = (record[n] for n in ("task", "key", "mode"))
    folder = OUT / "verification" / t / k
    done = folder / "result.json"
    if done.exists():
        assert read(done)["command_sha256"] == record["sha256"]
        return t, k, read(done)["passed_geometry"]
    command = ROOT / record["command"]
    digest = sha(command)
    assert digest == record["sha256"]
    x = load(command)
    p = processes[t]
    assert np.array_equal(x["T_C_B0"], p.base) and np.array_equal(x["T_C_O"], p.data["T_C_O"])
    assert np.array_equal(x["T_F_TCP"], p.tool_180)
    assert str(x["source_target_sha256"]) == rows[t]["target_sha256"]
    base, params = x["original_tcp_target"], x["process_parameters"]
    T = x["nominal_tcp_target"]
    (d0, d1), tilt_max = MODES[mode]
    np.testing.assert_array_equal(params[:, 0], x["distance_mm"])
    reference = np.array([interpolate(p.reference, int(j), a) for j, a in x["sample_mapping"]])
    ref_error = np.linalg.norm(reference[:, :3] - base[:, :3], axis=1).max()
    assert ref_error < 1e-9 and np.max(angular_distance(reference[:, 3:], base[:, 3:])) < 1e-8
    assert np.max(abs(T[:, :3] - base[:, :3])) < 1e-9
    q = x["q"]
    robot = geo.scene.robot
    limits = robot.limits.copy()
    limits[0] = p.data["rail_limits_m"]
    flange = robot.fk(q)
    tcp = tool_poses(flange, p.tool_180)
    tcp[:, :3] += sample_vectors(tcp) * ((x["distance_mm"] - 180.0) * 0.001)[:, None]
    rm = np.linalg.norm(tcp[:, :3] - T[:, :3], axis=1).max() * 1000.0
    rr = np.rad2deg(angular_distance(tcp[:, 3:], T[:, 3:])).max()
    coarse = q[x["node_indices"]]
    steps_good = np.all(abs(np.diff(q, axis=0)) <= np.r_[0.002, np.repeat(np.deg2rad(0.5), 6)]) and np.all(
        abs(np.diff(coarse, axis=0)) <= np.r_[0.020, np.repeat(np.deg2rad(7.0), 6)]
    )
    max_tilt = float(max(angle(sample_vectors(T), sample_vectors(base))))
    valid = bool(
        rm <= 0.1
        and rr <= 0.1
        and steps_good
        and (q >= limits[:, 0]).all()
        and (q <= limits[:, 1]).all()
        and max_tilt <= tilt_max + 1e-7
        and np.linalg.norm(params[:, 2:], axis=1).max() <= tilt_max + 1e-7
        and d0 - 1e-7 <= params[:, 0].min()
        and params[:, 0].max() <= d1 + 1e-7
    )
    folder.mkdir(parents=True, exist_ok=True)
    r = dict(
        task=t,
        key=k,
        mode=mode,
        command=record["command"],
        method=record["method"],
        command_sha256=digest,
        states=len(q),
        fk_position_mm=float(rm),
        fk_rotation_deg=float(rr),
        tilt_max_deg=max_tilt,
        distance_range_mm=[float(params[:, 0].min()), float(params[:, 0].max())],
        original_rotation_max_deg=float(np.rad2deg(angular_distance(T[:, 3:], base[:, 3:])).max()),
        position_and_parameters=valid,
        ray=sight_record(x),
        arm_pass=False,
        passed_geometry=False,
    )
    if not valid:
        r["failure"] = "distance_or_pose_or_continuity"
        write(done, r)
        return t, k, False
    geo.base(x["T_C_B0"])
    g, samples = gun_audit(x)
    write(folder / "gun.json", g)
    np.savez_compressed(folder / "gun_queries.npz", samples=samples)
    env_min = min(g["lower_mm"][:6])
    self_min = min(g["lower_mm"][6:])
    surface_hits = sum(g["hit_queries"][:6])
    arm_hits = sum(g["hit_queries"][6:])
    environment_ok = bool(env_min > 20.0 and not surface_hits and not g["unresolved"])
    gun_self_ok = bool(self_min > 0.0 and not arm_hits and not g["unresolved"] and mounting["passed"])
    arm = {}
    for tag, states in (("coarse", coarse), ("dense", q)):
        inp = folder / (tag + ".npz")
        np.savez_compressed(inp, q=states, T_C_B0=x["T_C_B0"])
        a = arm_audit(
            geo.scene,
            load(inp),
            folder / tag,
            dict(
                key=t + "_" + k + "_" + tag,
                sha256=sha(inp),
                path=inp.relative_to(ROOT).as_posix(),
                audit_code_sha256=sha(ROOT / "scripts/v42_audit.py"),
            ),
        )
        passed = clear(a) and a["unresolved_leaves"] == 0
        contain = (
            containment.audit(folder / tag, folder / (tag + "_inclusion"))["passed"] if passed else False
        )
        arm[tag] = dict(
            passed=bool(passed and contain),
            query_sha256=a["query_sha256"],
            queries=a["queries"],
            distances_mm={name: v["interval_lower_mm"] for name, v in a["results"].items()},
        )
    arm_ok = all(a["passed"] for a in arm.values())
    r.update(
        arm_pass=arm_ok,
        arm=arm,
        gun_environment_pass=environment_ok,
        gun_self_pass=gun_self_ok,
        gun_surface_free=bool(env_min > 0 and not surface_hits),
        gun_surface_hits=surface_hits,
        gun_uncertified=g["unresolved"],
        gun_min_sample_mm=min(g["sample_min_mm"][:6]),
        gun_source_lower_mm=min(g["lower_mm"][:3]),
        gun_lod_lower_mm=min(g["lower_mm"][3:6]),
        gun_self_lower_mm=self_min,
        gun_query_sha256=sha(folder / "gun_queries.npz"),
        gun_queries=g["queries"],
        passed_geometry=arm_ok and environment_ok and gun_self_ok,
    )
    if not r["passed_geometry"]:
        r["failure"] = (
            "arm"
            if not arm_ok
            else "gun_self"
            if not gun_self_ok
            else ("gun_intersection" if surface_hits else "gun_clearance_below_20")
        )
    write(done, r)
    return t, k, r["passed_geometry"]


def sight_record(data):
    values = data["ray_risk_nodes"]
    hits = values[np.isfinite(values[:, 1])]
    return dict(
        nodes=len(values),
        hit_nodes=len(hits),
        cross_part_nodes=int(hits[:, 3].sum()),
        early_nodes=int((hits[:, 1] < -0.1).sum()),
        median_first_mm=float(np.median(hits[:, 1])) if len(hits) else None,
        ray_penalty_mean=float(np.mean(values[:, 0])),
    )


def main():
    global geo, containment, processes, rows, mounting
    a = argparse.ArgumentParser()
    a.add_argument("--workers", type=int, default=8)
    args = a.parse_args()
    resolved = {t: row_data(t) for t in HARD}
    processes = {t: Process(t, d) for t, (r, d) in resolved.items()}
    rows = {t: r for t, (r, d) in resolved.items()}
    mounting = read(V54 / "mount_detail.json")
    geo = Geometry()
    containment = ContainmentScene()
    v54_audit.geometry = geo
    submitted = {}
    seen = set()
    with mp.get_context("fork").Pool(args.workers) as pool:
        while True:
            waits = not all((OUT / "planning" / t / "done.json").exists() for t in HARD)
            for f in sorted((OUT / "planning").glob("*/*/available.json")):
                for r in read(f)["commands"]:
                    key = (r["task"], r["key"])
                    if key in seen:
                        continue
                    seen.add(key)
                    submitted[key] = pool.apply_async(verify, (r,))
            for key in list(submitted):
                if submitted[key].ready():
                    print("CHECKED", *submitted.pop(key).get(), flush=True)
            if not (waits or submitted):
                break
            time.sleep(4.0)
    write(OUT / "verification_done.json", dict(attempts=len(seen)))


if __name__ == "__main__":
    main()
