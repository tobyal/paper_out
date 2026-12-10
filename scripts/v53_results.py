"""Recompute pass/fail from archived commands and measured USD flange poses, without mixing tool configurations."""

import argparse
import csv
from collections import Counter

import numpy as np
from v5_common import OUT as OLD
from v5_common import ROOT, clear, load, read, sha, write

from industrial_cppflow.geometry import angular_distance, tool_poses

OUT = ROOT / "results/v53"
PUB = ROOT / "results/aggregate/v53"


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def save(name, rows):
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with (PUB / (name + ".csv")).open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fields, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def frozen_history():
    manifest = ROOT / "deliveries/v52_failure_rescue_20261210.manifest.json"
    history = read(manifest)
    for name, digest in history["files"].items():
        assert sha(ROOT / name) == digest, name
    assert len(history["files"]) == history["count"]
    result = dict(count=history["count"], sha256=sha(manifest))
    path = OUT / "v52_frozen.json"
    if path.exists():
        assert read(path) == result
    else:
        write(path, result)


def measurement(file, folder):
    v = read(folder / "validation.json")
    m = load(folder / "measurements.npz")
    d = load(file)
    assert (
        sha(file) == v["reference_sha256"] and sha(folder / "measurements.npz") == v["measurement_sha256"]
    )
    assert (
        sha(ROOT / "scripts/v53_isaac.py") == v["source_sha256"]
        and (folder / "scene.usda").stat().st_size > 0
    )
    assert np.array_equal(m["q"], d["q"]) and np.array_equal(m["reference_tcp"], d["nominal_tcp_target"])
    tcp = tool_poses(m["actual"], d["T_F_TCP"])
    ref = d["nominal_tcp_target"]
    p = np.linalg.norm(tcp[:, :3] - ref[:, :3], axis=1) * 1000
    r = np.rad2deg(angular_distance(tcp[:, 3:], ref[:, 3:]))
    assert (
        np.max(np.abs(p - m["tcp_position_error_mm"])) < 1e-7
        and np.max(np.abs(r - m["tcp_rotation_error_deg"])) < 1e-6
    )
    assert (v["status"] == "PASSED") == bool(p.max() <= 0.1 and r.max() <= 0.1)
    return dict(
        passed=v["status"] == "PASSED",
        states=len(p),
        position_max_mm=float(p.max()),
        rotation_max_deg=float(r.max()),
        reference_sha256=sha(file),
        measurement_sha256=sha(folder / "measurements.npz"),
    )


def gun_interval(row, path):
    gun = read(path)
    assert gun["command_sha256"] == row["reference_sha256"] and gun["states"] == row["states"]
    hit = bool(gun["source_hits"] or gun["lod_hits"])
    if hit:
        decision = "intersection"
    elif gun["unresolved"]:
        decision = "uncertified"
    elif gun["lower_mm"] > 20:
        decision = "over_20_mm"
    elif gun["lower_mm"] > 0 and gun["sample_min_mm"] <= 20:
        decision = "under_margin"
    else:
        raise ValueError((path, gun))
    row.update(
        gun_source_hits=gun["source_hits"],
        gun_lod_hits=gun["lod_hits"],
        gun_lower_mm=gun["lower_mm"],
        gun_sample_min_mm=gun["sample_min_mm"],
        gun_unresolved=gun["unresolved"],
        gun_queries=gun["queries"],
        gun_decision=decision,
        gun_scope="dense_and_intervals",
        gun_intersection=hit,
    )


def previous(interim):
    old = {r["task"]: r for r in read(OLD / "final_selection.json")["selection"]}
    old["R11_W030"] = dict(dense_audit="results/v51/validation/R11_W030/commands_fcl")
    source = {r["task"]: r for r in read(OUT / "baseline_provenance.json")}
    controls = {}
    for t in read(OUT / "baseline_queue.json")["tasks"]:
        task = t["task"]
        row = measurement(ROOT / t["reference"], ROOT / t["output"])
        folder = ROOT / old[task]["dense_audit"]
        s = read(folder / "summary.json")
        assert clear(s) and s["query_sha256"] == source[task]["dense_query_sha256"] == sha(
            folder / "queries.npz"
        )
        row.update(
            task=task,
            config="base",
            method="historical commands replayed",
            source_lower_mm=s["results"]["source"]["interval_lower_mm"],
            lod_lower_mm=s["results"]["lod"]["interval_lower_mm"],
            self_lower_mm=s["results"]["self"]["interval_lower_mm"],
        )
        if not interim:
            gun_interval(row, OUT / "gun_baseline" / (task + ".json"))
        controls[task] = row
    assert len(controls) == 142
    return controls


def collect(z):
    rows = {}
    for p in sorted((z / "plan").glob("*/*/result.json")):
        r = read(p)
        k = r["config"]
        t = r["task"]
        folder = z / "validation" / k / t
        row = dict(
            task=t,
            config=k,
            method=r["method"],
            precheck=r["geometry_precheck"],
            passed=False,
            states=0,
            seconds=r["seconds"],
        )
        if (p.parent / "flow.json").exists():
            trial = read(p.parent / "flow.json")
            row.update(
                flow_passed=trial["geometry_precheck"],
                flow_empty_layers=trial["gaps"],
                flow_seconds=trial["seconds"],
                flow_timed_mask_incomplete=trial["mask_interrupted"],
            )
            row["flow_ratio"] = trial.get("ratio")
            if not trial["geometry_precheck"]:
                if trial["gaps"]:
                    row["flow_failure"] = "empty_layers"
                elif "ratio" not in trial:
                    row["flow_failure"] = "fixed_rail_projection"
                elif trial["ratio"] > 1:
                    row["flow_failure"] = "continuity"
                else:
                    row["flow_failure"] = "dense_path_or_geometry"
            if not trial["geometry_precheck"]:
                row["seconds"] += trial["seconds"]
        if r["geometry_precheck"]:
            g = read(folder / "verified.json")
            assert g["command_sha256"] == r["command_sha256"] == sha(p.parent / "command.npz")
            for tag in ["coarse", "dense"]:
                a = g["results"][tag]
                assert sha(folder / tag / "queries.npz") == a["query_sha256"]
                if a["passed"]:
                    inc = read(folder / (tag + "_inclusion") / "summary.json")
                    assert inc["passed"] and inc["identity"]["query_sha256"] == a["query_sha256"]
            row["independent_geometry"] = g["passed"]
            d = g["results"]["dense"]["lower_mm"]
            row.update(source_lower_mm=d["source"], lod_lower_mm=d["lod"], self_lower_mm=d["self"])
            if g["passed"]:
                row.update(measurement(p.parent / "command.npz", folder / "isaac"))
            if z.name == "uniform" and g["passed"]:
                gun_interval(row, folder / "gun.json")
                logged = read(OUT / "contacts" / (t + ".json"))
                assert (
                    logged["command_sha256"] == row["reference_sha256"]
                    and logged["states"] == row["states"]
                )
                for model in ["source", "lod"]:
                    hits = {c["index"] for c in logged["contacts"] if c["model"] == model}
                    assert len(hits) <= row["gun_" + model + "_hits"]
                row["gun_command_hits"] = len({c["index"] for c in logged["contacts"]})
        else:
            row.update(
                failed_layer=r.get("diagnostic", {}).get("empty_dp_layer"),
                connected_nodes=r.get("connected_nodes"),
            )
        rows[k, t] = row
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--interim", action="store_true")
    a = parser.parse_args()
    PUB.mkdir(parents=True, exist_ok=True)
    if a.interim and (PUB / "summary.json").exists() and read(PUB / "summary.json")["complete"]:
        parser.error("A complete summary already exists. Run without --interim.")
    frozen_history()
    cohort = read(OUT / "cohort.json")
    tools = {r["task"]: r["tool"] for r in cohort["windows"]}
    origin = {r["task"]: r["old"] for r in cohort["windows"]}
    base = previous(a.interim)
    sensitivity = collect(OUT)
    cad = collect(OUT / "cad")
    roll = collect(OUT / "roll")
    uniform = {} if a.interim else collect(OUT / "uniform")
    if not a.interim:
        assert len(uniform) == 162
    save("simulated_baseline", list(base.values()))
    save("planning_attempts", [*sensitivity.values(), *cad.values(), *roll.values(), *uniform.values()])
    variants = {}
    summary = []
    final = []
    provenance = []
    for name in ["V52_replay", "frame_sensitivity", "CAD_relative", "CAD_75_standoff"] + (
        [] if a.interim else ["uniform_standoff"]
    ):
        chosen = []
        for t, tool in sorted(tools.items()):
            if name == "V52_replay":
                z = base.get(t, dict(task=t, config="base", passed=False, states=0))
            elif name == "uniform_standoff":
                z = uniform["common_" + tool, t]
            elif tool == "0":
                z = base[t]
            elif name == "frame_sensitivity":
                z = sensitivity[read(OUT / ("selection_" + tool + ".json"))["key"], t]
            elif name == "CAD_75_standoff" and tool == "75":
                z = roll["axial75_30", t]
            else:
                z = cad[read(OUT / "cad" / ("selection_" + tool + ".json"))["key"], t]
            row = dict(**z, tool=tool, robot=t[:3], prior=origin[t])
            chosen.append(row)
            if name != "V52_replay" and row["config"] == "base":
                for field in list(row):
                    if field.startswith("gun_"):
                        del row[field]
            if name in ["CAD_relative", "CAD_75_standoff"] and row["passed"]:
                g = read(OUT / "gun" / row["config"] / (t + ".json"))
                assert g["command_sha256"] == row["reference_sha256"]
                row.update(
                    gun_source_hits=g["source_states"],
                    gun_lod_hits=g["lod_states"],
                    gun_scope="dense_only",
                    gun_command_hits=len(g["hits"]),
                )
            if "gun_source_hits" in row:
                row["gun_intersection"] = bool(row["gun_source_hits"] or row["gun_lod_hits"])
        passed = [r for r in chosen if r["passed"]]
        assert len(chosen) == 162
        variants[name] = chosen
        summary.append(
            dict(
                configuration=name,
                passed=len(passed),
                gains=sum(not r["prior"] for r in passed),
                losses=sum(r["prior"] and not r["passed"] for r in chosen),
                states=sum(r["states"] for r in passed),
                position_max_mm=max(r["position_max_mm"] for r in passed),
                rotation_max_deg=max(r["rotation_max_deg"] for r in passed),
                source_lower_mm=min(r["source_lower_mm"] for r in passed),
                lod_lower_mm=min(r["lod_lower_mm"] for r in passed),
                self_lower_mm=min(r["self_lower_mm"] for r in passed),
                gun_hit_windows=sum(r["gun_intersection"] for r in passed)
                if all("gun_intersection" in r for r in passed)
                else None,
                gun_command_hit_windows=sum(r["gun_command_hits"] > 0 for r in passed)
                if all("gun_command_hits" in r for r in passed)
                else None,
                gun_interval_over_20=sum(r["gun_decision"] == "over_20_mm" for r in passed)
                if all("gun_decision" in r for r in passed)
                else None,
            )
        )
    ranked = [r for r in summary if r["configuration"] in ["CAD_75_standoff", "uniform_standoff"]]
    selected = min(ranked, key=lambda r: (-r["passed"], r["gun_command_hit_windows"]))["configuration"]
    final = variants[selected]
    incoming = {x["task"]: ROOT / x["reference"] for x in read(OUT / "baseline_queue.json")["tasks"]}
    for row in final:
        if not row["passed"]:
            continue
        t = row["task"]
        tool = row["tool"]
        k = row["config"]
        if k == "base":
            command = incoming[t]
            measurement_path = OUT / "baseline" / t / "measurements.npz"
        else:
            z = OUT / ("uniform" if selected == "uniform_standoff" else "cad" if tool == "45" else "roll")
            command = z / "plan" / k / t / "command.npz"
            measurement_path = z / "validation" / k / t / "isaac/measurements.npz"
        assert (
            sha(command) == row["reference_sha256"] and sha(measurement_path) == row["measurement_sha256"]
        )
        provenance.append(
            dict(
                task=t,
                command=str(command.relative_to(ROOT)),
                measurements=str(measurement_path.relative_to(ROOT)),
                **{k: row[k] for k in ["config", "reference_sha256", "measurement_sha256"]},
            )
        )
    save("configurations", summary)
    save("task_results", final)
    save("all_configurations", [dict(campaign=k, **r) for k, values in variants.items() for r in values])
    write(OUT / "final_selection.json", dict(model=selected, selected=provenance))
    save("ecco75_matched", cohort["matched"])
    save("cohort_statistics", cohort["stats"])
    save("quadrant_diagnostics", read(OUT / "quadrants.json"))
    design = read(OUT / "cad/design.json")
    save(
        "head_geometry",
        [
            {k: v for k, v in r.items() if k not in ["basis", "apex_mm", "outward"]}
            for r in design["geometry"]
        ],
    )
    ablation = [r for f in sorted((OUT / "ablation").glob("*.json")) for r in read(f)["rows"]]
    save("fixed_rail_nodes", ablation)
    stats = []
    for tag in ["shared", "translation", "rotation", "relative", "native"]:
        for subset in ["raw", "witness"]:
            group = [r for r in ablation if r[subset] and r["variant"] == tag]
            stats.append(
                dict(
                    model=tag,
                    subset=subset,
                    n=len(group),
                    ik=sum(r["ik_branches"] > 0 for r in group),
                    upstream=sum(r["upstream_ok"] for r in group),
                    wrist=sum(r["wrist_ok"] for r in group),
                    jointly_clear=sum(r["jointly_clear"] for r in group),
                    wrist_upper_conflicts=sum(r["wrist_upper_mm"] < 20 for r in group),
                )
            )
    save("fixed_rail_ablation", stats)
    save("standoff_screen", read(OUT / "uniform/design.json")["sweep"])
    if not a.interim:
        diagnostics(variants, tools)
    pilot = []
    for p in sorted((OUT / "screen").glob("*/*.json")):
        r = read(p)
        pilot.append({k: v for k, v in r.items() if k not in ["node_ids", "surface_mm"]})
    save("transform_screen", pilot)
    follow = []
    for p in sorted((OUT / "roll/pilot/plan").glob("*/*/result.json")):
        r = read(p)
        follow.append(
            dict(
                task=r["task"],
                key=r["config"],
                precheck=r["geometry_precheck"],
                anchor_valid=r["anchor_valid"],
                nodes=r["nodes"],
                connected_nodes=r["connected_nodes"],
            )
        )
    save("roll_pilot", follow)
    report = dict(
        complete=not a.interim,
        selected=selected,
        configurations=summary,
        by_tool={},
        methods=dict(Counter(r["method"] for r in final)),
        recovered=[r["task"] for r in final if r["passed"] and not r["prior"]],
        lost=[r["task"] for r in final if not r["passed"] and r["prior"]],
        private_archive_v52_verified=read(OUT / "v52_frozen.json")["count"],
    )
    for tool in ["0", "45", "75"]:
        group = [r for r in final if r["tool"] == tool]
        report["by_tool"][tool] = dict(
            total=len(group),
            passed=sum(r["passed"] for r in group),
            gun_hits=sum(r.get("gun_intersection", False) for r in group),
            states=sum(r["states"] for r in group),
        )
    write(PUB / "summary.json", report)
    print(summary, flush=True)


def diagnostics(variants, tools):
    cohort = read(OUT / "cohort.json")
    contrast = []
    for success in [True, False]:
        group = [w for w in cohort["windows"] if w["tool"] == "75" and w["old"] == success]
        for name in ["z_mm", "station_distance_mm", "cross_axis", "axis_station_deg"]:
            q1, median, q3 = np.percentile([w[name] for w in group], [25, 50, 75])
            contrast.append(dict(original_pass=success, n=len(group), metric=name, q1=q1, median=median, q3=q3))
    save("ecco75_contrast", contrast)
    inputs = read(OUT / "input_audit.json")
    modules = cohort["modules"]
    write(
        PUB / "source_checks.json",
        dict(
            matched_files=sum(x["archive_matches"] and x["v52_matches"] for x in inputs["files"]),
            rapid_modules=len(modules),
            explicit_ecco_moves=sum(m["explicit"] for m in modules),
            consecutive_tool_changes=sum(m["changes"] for m in modules),
            shared_target_names=sum(m["same_named_targets_multiple_tools"] for m in modules),
            tool_or_workobject_declarations=sum(len(m["tooldata_or_wobjdata"]) for m in modules),
            programmed_target_instances=sum(w["programmed"] for w in cohort["windows"]),
            reference_nodes=sum(w["n"] for w in cohort["windows"]),
            gun_faces=read(OUT / "gun/registration.json")["faces"],
        ),
    )
    evidence = []
    for row in variants["uniform_standoff"]:
        if not row["passed"]:
            continue
        t = row["task"]
        contacts = read(OUT / "contacts" / (t + ".json"))["contacts"]
        for model, part in sorted(set((c["model"], c["part"]) for c in contacts)):
            group = [c for c in contacts if c["model"] == model and c["part"] == part]
            evidence.append(
                dict(
                    task=t,
                    tool=tools[t],
                    model=model,
                    part=part,
                    first_index=group[0]["index"],
                    last_index=group[-1]["index"],
                    states=len(group),
                    witness_axial_min_mm=min(c["axial_min_mm"] for c in group),
                    witness_axial_max_mm=max(c["axial_max_mm"] for c in group),
                )
            )
    if evidence:
        save("gun_contacts", evidence)
    decisions = []
    for campaign in ["V52_replay", "uniform_standoff"]:
        for field in ["tool", "robot", "prior"]:
            for value in sorted(set(r[field] for r in variants[campaign])):
                group = [r for r in variants[campaign] if r[field] == value]
                status = Counter(r.get("gun_decision", "no_valid_commands") for r in group)
                decisions.append(
                    dict(
                        campaign=campaign,
                        group=field,
                        value=value,
                        windows=len(group),
                        main_chain=sum(r["passed"] for r in group),
                        states=sum(r["states"] for r in group),
                        **{
                            k: status[k]
                            for k in [
                                "over_20_mm",
                                "under_margin",
                                "intersection",
                                "uncertified",
                                "no_valid_commands",
                            ]
                        },
                    )
                )
    save("gun_intervals", decisions)
    rotation = []
    for tool in ["45", "75"]:
        r = read(OUT / "cad" / ("selection_" + tool + ".json"))
        for k, n in r["source_rail_reach"].items():
            rotation.append(
                dict(tool=tool, clock_deg=int(k.split("_")[-1]), rail_ik=n, selected=k == r["key"])
            )
    save("clock_screen", rotation)
    timing = []
    for tool in ["all", "0", "45", "75"]:
        rows = [r for r in variants["uniform_standoff"] if tool == "all" or r["tool"] == tool]
        seconds = [r["seconds"] for r in rows]
        timing.append(
            dict(
                tool=tool,
                n=len(rows),
                flow=sum(r["flow_passed"] for r in rows),
                supplemental=sum(not r["flow_passed"] for r in rows),
                p50_s=float(np.median(seconds)),
                p95_s=float(np.percentile(seconds, 95)),
                total_s=sum(seconds),
                max_s=max(seconds),
            )
        )
    save("planning_time", timing)


if __name__ == "__main__":
    main()
