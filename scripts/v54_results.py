"""Calculate complete acceptance per fixed-distance policy from verified commands and measured USD poses."""

import argparse
from collections import Counter

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, read, sha, write
from v54_geometry import OUT, V53, history
from v54_policy import PUBLIC, table

from industrial_cppflow.geometry import angular_distance, tool_poses

METRICS = (
    "main_replay",
    "gun_surface_free",
    "gun_margin_pass",
    "gun_self_pass",
    "full",
    "strict_pose",
    "process_pose",
)
LABELS = ("v53_rechecked", "nominal_strict", "nominal_process", "expanded_strict", "expanded_process")


def max_errors(a, b):
    return (
        float(np.linalg.norm(a[:, :3] - b[:, :3], axis=1).max() * 1000),
        float(np.rad2deg(angular_distance(a[:, 3:], b[:, 3:])).max()),
    )


def compare_isaac(row, directory, assembly_digest, rig):
    v = read(directory / "validation.json")
    r = ROOT / row["command"]
    m = directory / "measurements.npz"
    assert sha(r) == row["digest"] == v["reference_sha256"]
    assert v["measurement_sha256"] == sha(m) and v["source_sha256"] == sha(ROOT / "scripts/v54_isaac.py")
    assert v["gun_asset_sha256"] == assembly_digest and v["gun_triangles"] == 104377
    x = load(r)
    a = load(m)
    assert np.array_equal(a["q"], x["q"])
    assert np.array_equal(a["reference_tcp"], x["nominal_tcp_target"])
    expected = x.get("original_tcp_target", x["nominal_tcp_target"])
    assert np.array_equal(a["original_tcp"], expected)
    recomputed = tool_poses(a["actual"], x["T_F_TCP"])
    measurement_err = max_errors(recomputed, a["measured_tcp"])
    assert measurement_err[0] < 1e-7 and measurement_err[1] < 1e-6
    rot = Rotation.from_quat(a["actual"][:, [4, 5, 6, 3]]).as_matrix()
    assert np.max(abs(a["gun_world"][:, :3, :3] - rot @ rig[:3, :3])) < 1e-6
    assert np.max(abs(a["gun_world"][:, :3, 3] - (a["actual"][:, :3] + rot @ rig[:3, 3]))) < 1e-6
    original_pos, original_ang = max_errors(recomputed, expected)
    measured_pos, measured_ang = max_errors(recomputed, a["reference_tcp"])
    axes = Rotation.from_quat(recomputed[:, [4, 5, 6, 3]]).as_matrix()[:, :, 2]
    axes_expect = Rotation.from_quat(expected[:, [4, 5, 6, 3]]).as_matrix()[:, :, 2]
    axis_max = float(
        np.rad2deg(
            np.arctan2(
                np.linalg.norm(np.cross(axes, axes_expect), axis=1),
                np.einsum("ij,ij->i", axes, axes_expect),
            )
        ).max()
    )
    tcp = measured_pos <= 0.1 and measured_ang <= 0.1
    assert tcp == (v["status"] == "PASSED")
    strict = original_pos <= 0.1 and original_ang <= 0.1
    window_limit = 10.1 if row["kind"] == "tilt_drag" else 0.1
    process = original_pos <= 0.1 and axis_max <= window_limit
    return dict(
        isaac_pass=tcp,
        strict_pose=strict,
        process_pose=process,
        states=len(a["q"]),
        position_max_mm=measured_pos,
        rotation_max_deg=measured_ang,
        original_position_max_mm=original_pos,
        original_rotation_max_deg=original_ang,
        spray_axis_delta_deg=axis_max,
        measurement_sha256=v["measurement_sha256"],
    )


def failure(row):
    if row.get("full"):
        return ""
    if not row.get("command"):
        return "no_continuous_plan"
    if not row.get("body_pass"):
        return "main_chain_geometry"
    if not row.get("isaac_pass"):
        return "isaac_tcp"
    if not (row.get("strict_pose") or row.get("process_pose")):
        return "process_pose"
    if not row.get("gun_self_pass") or not row.get("mount_pass"):
        return "gun_arm_collision"
    if row.get("gun_hits", 0) > 0:
        return "gun_vehicle_intersection"
    if row.get("gun_unresolved", 0) > 0:
        return "interval_uncertified"
    return "gun_under_20_mm"


def add_evidence(row, directory, digest, rig, partial=False):
    row = dict(row)
    if row["body_pass"]:
        if partial and not (directory / "validation.json").exists():
            row["pending_replay"] = True
        else:
            row.update(compare_isaac(row, directory, digest, rig))
    row["main_replay"] = row["body_pass"] and row.get("isaac_pass", False)
    pose = row.get("strict_pose", False) if row["kind"] == "strict" else row.get("process_pose", False)
    row["full"] = all(
        (row["main_replay"], pose, row["gun_margin_pass"], row["gun_self_pass"], row["mount_pass"])
    )
    row["failure"] = failure(row)
    return row


def baseline(t, e, digest, rig, partial):
    g = read(V53 / "uniform/validation" / e["config"] / t / "gun.json")
    self = read(OUT / "baseline_self" / t / "result.json")
    assert g["command_sha256"] == self["command_sha256"] == e["reference_sha256"]
    mount = read(OUT / "mount_detail.json")
    row = dict(
        task=t,
        command=e["command"],
        digest=e["reference_sha256"],
        method="V5.3 command rechecked",
        distance_mm=80,
        result_key="original",
        kind="strict",
        body_pass=True,
        gun_hits=g["source_hits"] + g["lod_hits"],
        gun_mm=g["lower_mm"],
        gun_min_mm=g["sample_min_mm"],
        gun_unresolved=g["unresolved"],
        gun_margin_pass=g["lower_mm"] > 20 and g["unresolved"] == 0,
        gun_surface_free=not (g["source_hits"] + g["lod_hits"]) and g["lower_mm"] > 0,
        gun_self_pass=self["passed"],
        gun_self_mm=min(self["lower_mm"]),
        mount_pass=mount["passed"],
    )
    return add_evidence(row, OUT / "isaac/baseline" / t, digest, rig, partial)


def rank(r):
    # Prefer exact process orientation when it passes full geometric acceptance.
    return (
        r["full"],
        r.get("main_replay", False),
        r.get("gun_self_pass", False),
        r.get("gun_surface_free", False),
        r["full"] and r["kind"] == "strict",
        min(r.get("gun_mm", 0.0), 20.0),
        -r.get("original_rotation_max_deg", 0.0),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--partial", action="store_true")
    args = parser.parse_args()
    if not args.partial:
        assert read(OUT / "isaac/new_session/completed.json")["status"] == "COMPLETED"
        assert read(OUT / "isaac/base_session/completed.json")["tasks"] == 162
    entries = history()
    asset = OUT / "isaac_gun.npz"
    rig = load(asset)["registration"]
    digest = sha(asset)
    previous = {t: baseline(t, e, digest, rig, args.partial) for t, e in entries.items()}
    results = dict(v53_rechecked=previous)
    attempts = []
    policy = read(OUT / "policy.json")["primary"]
    for working, label in [(OUT / "nominal", "nominal"), (OUT, "expanded")]:
        strict = {}
        process = {}
        for t, e in entries.items():
            tool = e["config"].split("_")[-1]
            d = 80 if label == "nominal" else policy[tool]
            trial = working / "attempts" / t / "result.json"
            if not args.partial:
                plan = read(trial)
                assert plan["distance_mm"] == d
                expected_keys = {r["key"] for r in plan["commands"]}
                assert expected_keys == {
                    p.parent.name for p in (working / "verified" / t).glob("*/result.json")
                }, (label, t)
            candidates = []
            for f in sorted((working / "verified" / t).glob("*/result.json")):
                r = read(f)
                assert r["distance_mm"] == d
                dest = (
                    OUT / "isaac/baseline" / t if r["reused_arm"] else OUT / "isaac" / label / t / r["key"]
                )
                candidates.append(add_evidence(r, dest, digest, rig, args.partial))
            for r in candidates:
                attempts.append(dict(campaign=label, **r))
            missing = dict(task=t, distance_mm=d, failure="no_continuous_plan", full=False, body_pass=False)
            strict[t] = max((r for r in candidates if r["kind"] == "strict"), key=rank, default=missing)
            process[t] = max(candidates, key=rank, default=missing)
        results[label + "_strict"] = strict
        results[label + "_process"] = process
    summary = []
    task_rows = []
    selection = {}
    for label, rows in results.items():
        rows = list(rows.values())
        assert len(rows) == 162
        chosen = {}
        summary.append(
            dict(
                campaign=label,
                windows=len(rows),
                **{k: sum(r.get(k, False) for r in rows) for k in METRICS},
                states=sum(r.get("states", 0) for r in rows),
                gains=sum(r["full"] and not previous[r["task"]]["full"] for r in rows),
                losses=sum(not r["full"] and previous[r["task"]]["full"] for r in rows),
                failures=dict(Counter(r["failure"] for r in rows if not r["full"])),
            )
        )
        for r in rows:
            t = r["task"]
            chosen[t] = r
            task_rows.append(
                dict(
                    campaign=label,
                    tool=entries[t]["config"].split("_")[-1],
                    robot=t[:3],
                    prior_full=previous[t]["full"],
                    **r,
                )
            )
        selection[label] = chosen
    print(summary, flush=True)
    if args.partial:
        return

    def redact(r):
        return {k: v for k, v in r.items() if k not in ["command", "arms"]}

    table("task_results", [redact(r) for r in task_rows])
    table("planning_candidates", [redact(r) for r in attempts])
    table("campaigns", [{k: v for k, v in r.items() if k != "failures"} for r in summary])
    per_group = []
    for label in LABELS:
        subset = [r for r in task_rows if r["campaign"] == label]
        for category in ("tool", "robot"):
            for value in sorted({r[category] for r in subset}):
                rows = [r for r in subset if r[category] == value]
                per_group.append(
                    dict(
                        campaign=label,
                        category=category,
                        value=value,
                        windows=len(rows),
                        **{k: sum(r.get(k, False) for r in rows) for k in METRICS},
                    )
                )
    table("by_group", per_group)
    write(OUT / "selections.json", selection)
    final = selection["expanded_process"].values()
    passed = [r for r in final if r["main_replay"]]
    complete = [r for r in passed if r["full"]]
    extra = dict(
        selected_adjusted=sum(r["kind"] != "strict" for r in passed),
        adjusted_full=sum(r["kind"] != "strict" for r in complete),
        maximum_command_error_mm=max(r["position_max_mm"] for r in passed),
        maximum_command_error_deg=max(r["rotation_max_deg"] for r in passed),
        minimum_gun_20_lower_mm=min(r["gun_mm"] for r in complete),
        minimum_gun_arm_lower_mm=min(r["gun_self_mm"] for r in passed),
    )
    write(
        PUBLIC / "summary.json",
        dict(
            campaigns=summary,
            expanded_tool_distance_mm=policy,
            asset_faces=104377,
            expanded_evidence=extra,
            prior_model="V5.3 nominal 80 mm",
            source_mount=read(OUT / "mount_detail.json"),
        ),
    )


if __name__ == "__main__":
    main()
