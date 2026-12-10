"""Recompute Isaac measurements, verify immutable controls and summarize each process window."""

import csv

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, read, sha, write
from v55_model import HARD, OUT, PUBLIC, V54, rotation_distance
from v55_search import MODES

from industrial_cppflow.geometry import angular_distance, tool_poses


def save(name, rows):
    if not rows:
        return
    PUBLIC.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with (PUBLIC / (name + ".csv")).open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fields, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def axis(p):
    return Rotation.from_quat(p[:, [4, 5, 6, 3]]).as_matrix()[:, :, 2]


def measure(command, directory, identity, asset, script_hash):
    p = ROOT / command
    assert sha(p) == identity
    x = load(p)
    m = directory / "measurements.npz"
    r = read(directory / "validation.json")
    assert r["reference_sha256"] == identity and r["measurement_sha256"] == sha(m)
    assert r["source_sha256"] == script_hash and r["gun_asset_sha256"] == asset["sha"]
    assert r["gun_triangles"] == len(asset["triangles"]) == 104377
    h = load(m)
    assert np.array_equal(h["q"], x["q"]) and np.array_equal(h["reference_tcp"], x["nominal_tcp_target"])
    original = x.get("original_tcp_target", x["nominal_tcp_target"])
    assert np.array_equal(h["original_tcp"], original)
    ref = h["reference_tcp"]
    tcp = tool_poses(h["actual"], x["T_F_TCP"])
    if "distance_mm" in x:
        params = x["process_parameters"][x["node_indices"]]
        changes = np.diff(params, axis=0)
        changes[:, 1] = rotation_distance(params[1:, 1], params[:-1, 1])
        assert np.all(abs(changes) <= np.array([10.0, 8.0, 3.5, 3.5]) + 1e-7)
        tcp[:, :3] += axis(tcp) * ((x["distance_mm"] - 180.0) * 0.001)[:, None]
        offsets = x["T_F_TCP"][:3, 3] + (x["distance_mm"][:, None] - 180.0) * 0.001 * x["T_F_TCP"][:3, 2]
    else:
        offsets = np.broadcast_to(x["T_F_TCP"][:3, 3], (len(x["q"]), 3))
    assert np.allclose(h["tool_offsets"], offsets, rtol=0, atol=1e-13)
    assert np.max(abs(tcp[:, :3] - h["measured_tcp"][:, :3])) < 1e-9
    assert max(angular_distance(tcp[:, 3:], h["measured_tcp"][:, 3:])) < 1e-8
    arm_rotation = Rotation.from_quat(h["actual"][:, [4, 5, 6, 3]]).as_matrix()
    world = h["gun_world"]
    rig = asset["registration"]
    assert np.max(abs(world[:, :3, :3] - arm_rotation @ rig[:3, :3])) < 1e-6
    assert np.max(abs(world[:, :3, 3] - (h["actual"][:, :3] + arm_rotation @ rig[:3, 3]))) < 1e-6
    p0 = float(np.linalg.norm(tcp[:, :3] - ref[:, :3], axis=1).max() * 1000)
    a0 = float(np.rad2deg(angular_distance(tcp[:, 3:], ref[:, 3:])).max())
    pp = float(np.linalg.norm(tcp[:, :3] - original[:, :3], axis=1).max() * 1000)
    aa = float(np.rad2deg(angular_distance(tcp[:, 3:], original[:, 3:])).max())
    ax = axis(tcp)
    org = axis(original)
    tilt = float(
        np.rad2deg(
            np.arctan2(np.linalg.norm(np.cross(ax, org), axis=1), np.einsum("ij,ij->i", ax, org))
        ).max()
    )
    assert (p0 <= 0.1 and a0 <= 0.1) == (r["status"] == "PASSED")
    result = dict(
        isaac_pass=p0 <= 0.1 and a0 <= 0.1,
        isaac_position_mm=p0,
        isaac_rotation_deg=a0,
        original_position_mm=pp,
        original_rotation_deg=aa,
        spray_axis_delta_deg=tilt,
        strict_pose=pp <= 0.1 and aa <= 0.1,
        states=len(x["q"]),
        measurement_sha256=sha(m),
    )
    if "distance_mm" in x:
        for k, label in enumerate(("distance", "spin", "tilt", "drag")):
            result[label + "_parameter_min"] = float(x["process_parameters"][:, k].min())
            result[label + "_parameter_max"] = float(x["process_parameters"][:, k].max())
    return result


def base_row(r, source):
    g = read(V54 / "verified" / r["task"] / r["key"] / "gun.json")
    return dict(
        task=r["task"],
        command=r["command"],
        command_sha256=r["digest"],
        mode="v54",
        key=r["key"],
        method=r["method"],
        distance_min_mm=180.0,
        distance_max_mm=180.0,
        isaac_pass=r["isaac_pass"],
        arm_pass=r["body_pass"],
        gun_self_pass=r["gun_self_pass"],
        gun_surface_free=r["gun_surface_free"],
        gun_environment_pass=r["gun_margin_pass"],
        gun_source_lower_mm=min(g["lower_mm"][:3]),
        gun_lod_lower_mm=min(g["lower_mm"][3:6]),
        full=r["full"],
        states=r["states"],
        strict_pose=r["strict_pose"],
        evidence_origin=source,
        failure=r["failure"],
    )


def assess_candidate(r, asset, script_hash):
    row = dict(r)
    row["distance_min_mm"], row["distance_max_mm"] = row.pop("distance_range_mm")
    row["full"] = False
    row["isaac_pass"] = False
    row["strict_pose"] = False
    if r["arm_pass"]:
        row.update(
            measure(
                r["command"],
                OUT / "isaac/candidate" / r["task"] / r["key"],
                r["command_sha256"],
                asset,
                script_hash,
            )
        )
    angle = MODES[r["mode"]][1]
    row["full"] = bool(
        r["passed_geometry"]
        and row["isaac_pass"]
        and row["original_position_mm"] <= 0.1
        and row["spray_axis_delta_deg"] <= angle + 0.1
    )
    row["evidence_origin"] = "V5.5 full-mesh FCL and Isaac"
    if not row["full"]:
        row["failure"] = row.get("failure", "isaac_or_process_pose")
    return row


def score(r):
    return (
        r["full"],
        r["arm_pass"] and r["isaac_pass"],
        r.get("gun_self_pass", False),
        r.get("gun_surface_free", False),
        min(r.get("gun_source_lower_mm", 0.0), r.get("gun_lod_lower_mm", 0.0)),
        -r.get("ray", {}).get("ray_penalty_mean", 0.0),
    )


def reduce_row(r):
    keys = list(r)
    row = {k: r[k] for k in keys if not isinstance(r[k], (dict, list, tuple)) and k != "command"}
    for k, v in r.get("ray", {}).items():
        row["ray_" + k] = v
    return row


def public_evidence():
    node_rows = []
    for f in sorted((OUT / "nodes").glob("*/*/*.json")):
        n = read(f)
        x = load(f.with_suffix(".npz"))["evaluations"]
        (lo, hi), cap = MODES[n["mode"]]
        use = (
            (x[:, 0] >= lo - 1e-9)
            & (x[:, 0] <= hi + 1e-9)
            & (np.linalg.norm(x[:, 2:4], axis=1) <= cap + 1e-9)
        )
        valid = x[use]
        assert len(valid)
        v = valid[valid[:, 4].argmax()]
        node_rows.append(
            dict(
                task=n["task"],
                mode=n["mode"],
                node=n["node"],
                raw_node=n["raw_node"],
                best_mm=float(v[4] * 1000.0),
                distance_mm=float(v[0]),
                spin_deg=float(v[1]),
                tilt_deg=float(v[2]),
                drag_deg=float(v[3]),
                valid_evaluations=len(valid),
                discarded=len(x) - len(valid),
                nonzero_overlap_proxy=int(((x[:, 4] == 0) & (x[:, 5] < 0) & use).sum()),
                proxy_polish_calls=n["counts"]["active"],
                time_s=n["seconds"],
            )
        )
    save("continuous_node_search", node_rows)
    sight = []
    for mode in MODES:
        for task in HARD:
            for path in sorted((OUT / "enriched_bounded" / mode / task).glob("*.npz")):
                x = load(path)["candidates"]
                valid = x[(x[:, 4] > 20.0) & np.isfinite(x[:, 6])]
                sight.append(
                    dict(
                        task=task,
                        mode=mode,
                        node=int(path.stem),
                        candidates_over_20_with_hit=len(valid),
                        no_early_hit=int((valid[:, 6] >= -0.1).sum()),
                        same_reference_part=int((valid[:, 8] == 0).sum()),
                        both=int(((valid[:, 6] >= -0.1) & (valid[:, 8] == 0)).sum()),
                    )
                )
    save("ray_candidate_tradeoff", sight)
    cert = [read(f) for f in sorted((OUT / "certificates").glob("*/*/*.json"))]
    save("parameter_box_certificates", cert)
    proof = []
    for label, name in (
        ("exact_reference", "terminal_proof_done"),
        ("tracking_tolerance", "tolerance_terminal_proof_done"),
    ):
        certificate = read(OUT / (name + ".json"))
        assert certificate["passed"]
        proof.extend(dict(coverage=label, **row) for row in certificate["records"])
    save("terminal_box_proof", proof)
    trials = []
    for f in sorted((OUT / "planning").glob("*/*/result.json")):
        d = read(f)
        for t in d["trials"]:
            trials.append(
                dict(
                    task=d["task"],
                    mode=d["mode"],
                    margin_mm=t["margin_mm"],
                    empty_nodes="/".join(map(str, t["empty_nodes"])),
                    process_graph_gap=t.get("process_graph_gap"),
                    joint_status="; ".join(
                        (x["reason"] or "connected") + "@" + str(x.get("node", ""))
                        for x in t.get("joint", [])
                    ),
                )
            )
    save("planning_trials", trials)
    source = read(OUT / "station_evidence.json")
    closure = source["closure_3dxml"]
    checks = dict(
        paired=source["paired"],
        closure_zip_members=closure["members"],
        closure_static_usd=[
            {k: u[k] for k in ("meshes", "time_samples", "up_axis", "metres_per_unit")}
            for u in source["usd"]
        ],
        operations={
            t: dict(
                program_points=r["program_points"],
                reference_nodes=r["discrete_nodes"],
                explicit_panel_signals=len(r["operation_keyword_matches"]),
                source_door_hit_queries=r["source_gun_hit_queries"][-1],
            )
            for t, r in source["operations"].items()
        },
        closure_timing_confirmed=False,
        target_triangle_assignment_confirmed=False,
    )
    write(PUBLIC / "station_checks.json", checks)
    cq = read(OUT / "historical_contacts.json")["rows"]
    contacts = []
    for row in cq:
        if row["source_door_distance_mm"] > 0.0:
            continue
        w = row["triangle_witnesses"]
        contacts.append(
            dict(
                task=row["task"],
                campaign=row["mode"],
                node=row["node"],
                raw_node=row["raw_node"],
                witnesses=len(w),
                proxy_planes=row["proxy_plane_count"],
                axial_min_mm=min((v["axial_from_tip_mm"] for v in w), default=None),
                axial_max_mm=max((v["axial_from_tip_mm"] for v in w), default=None),
                radial_min_mm=min((v["radial_from_axis_mm"] for v in w), default=None),
                radial_max_mm=max((v["radial_from_axis_mm"] for v in w), default=None),
            )
        )
    save("closure_witnesses", contacts)
    return node_rows


def main():
    a = OUT / "isaac_gun.npz"
    asset = dict(load(a), sha=sha(a))
    script = sha(ROOT / "scripts/v55_isaac.py")
    stage = read(OUT / "isaac/session/completed.json")
    last = read(OUT / "replay_queue.json")
    assert stage["tasks"] == len(last["tasks"]) and last["complete"]
    assert read(OUT / "isaac/session/execution.json")["exit_code"] == 0
    proof = read(OUT / "retained_geometry.json")
    assert len(proof["rows"]) == 324 and proof["files"] == 11486
    old = read(V54 / "selections.json")
    strict = {t: base_row(v, "V5.4 frozen strict") for t, v in old["expanded_strict"].items()}
    baseline = {}
    for t, r in old["expanded_process"].items():
        row = base_row(r, "V5.4 geometry with V5.5 mounted replay")
        row.update(measure(r["command"], OUT / "isaac/baseline" / t, r["digest"], asset, script))
        assert row["isaac_pass"]
        baseline[t] = row
    successful = {t for t, r in baseline.items() if r["full"]}
    assert len(successful) == 160 and set(baseline) - successful == set(HARD)
    attempts = [
        assess_candidate(read(f), asset, script)
        for f in sorted((OUT / "verification").glob("*/*/result.json"))
    ]
    assert len(attempts) == read(OUT / "verification_done.json")["attempts"]
    rows = {"v54_strict": strict, "v54_process": baseline}
    for m in MODES:
        rows[m] = dict(baseline)
        for t in HARD:
            pool = [r for r in attempts if r["task"] == t and r["mode"] == m]
            rows[m][t] = max([baseline[t], *pool], key=score)
    final = dict(baseline)
    for t in HARD:
        candidates = [x for x in attempts if x["task"] == t]
        passing = [x for x in candidates if x["full"]]
        if passing:
            tight = min(list(MODES).index(x["mode"]) for x in passing)
            final[t] = max((x for x in passing if list(MODES).index(x["mode"]) == tight), key=score)
        else:
            final[t] = max([baseline[t], *candidates], key=score)
    rows["final"] = final
    statistics = []
    output = []
    for name, value in rows.items():
        assert len(value) == 162
        full = {t for t, r in value.items() if r["full"]}
        statistics.append(
            dict(
                campaign=name,
                windows=len(value),
                main_replay=sum(bool(r["arm_pass"] and r["isaac_pass"]) for r in value.values()),
                gun_surface_free=sum(r.get("gun_surface_free", False) for r in value.values()),
                full=len(full),
                strict_full=sum(r["full"] and r["strict_pose"] for r in value.values()),
                states=sum(r["states"] for r in value.values()),
                gains=len(full - successful),
                losses=len(successful - full),
            )
        )
        output.extend(
            dict(campaign=name, prior_pass=t in successful, **reduce_row(x)) for t, x in value.items()
        )
    save("campaigns", statistics)
    save("task_results", output)
    save("candidate_results", [reduce_row(x) for x in attempts])
    nodes = public_evidence()
    max_pos = max(r["isaac_position_mm"] for r in final.values())
    max_rot = max(r["isaac_rotation_deg"] for r in final.values())
    write(OUT / "final_selection.json", dict(rows=final))
    write(
        PUBLIC / "summary.json",
        dict(
            campaigns=statistics,
            baseline_geometry_evidence_files=proof["files"],
            actual_replays=stage["tasks"],
            search_records=len(nodes),
            focus={t: reduce_row(final[t]) for t in HARD},
            selected_modes={t: final[t]["mode"] for t in HARD},
            maximum_position_mm=max_pos,
            maximum_rotation_deg=max_rot,
            replay_source_sha256=script,
        ),
    )
    print(statistics, flush=True)


if __name__ == "__main__":
    main()
