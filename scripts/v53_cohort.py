"""Window-level contrasts, raw RAPID name matching and station-stratified paired diagnostics."""

import csv
import re
from collections import defaultdict

import numpy as np
from v5_common import ROOT, load, population, read, sha, write

from industrial_cppflow.geometry import angular_distance, pose_matrix

OUT = ROOT / "results/v53"


def main():
    audit = read(OUT / "input_audit.json")
    raw = ROOT / "data/raw/涂装工站"
    modules = []
    for entry in audit["files"]:
        p = raw / entry["file"]
        assert sha(p) == entry["sha256"]
        if p.suffix.lower() != ".mod":
            continue
        lines = p.read_text(encoding="utf-8-sig").splitlines()
        byname = defaultdict(set)
        moves = []
        declarations = []
        for i, line in enumerate(lines):
            line = line.split("!")[0]
            if re.search(r"\b(tooldata|wobjdata)\b", line, re.I):
                declarations.append(i + 1)
            match = re.search(r"\bMove\w*\s+(\w+)\s*,.*?\b(ECCO_\w+)", line, re.I)
            if match:
                target, tool = match.groups()
                byname[target].add(tool)
                moves.append((target, tool))
        modules.append(
            dict(
                file=p.name,
                tooldata_or_wobjdata=declarations,
                explicit=len(moves),
                changes=sum(a[1] != b[1] for a, b in zip(moves, moves[1:])),
                same_named_targets_multiple_tools=sum(len(v) > 1 for v in byname.values()),
            )
        )
    design = read(OUT / "cad/design.json")
    prior = {
        r["task"]: r["whole_path_passed"] == "True"
        for r in csv.DictReader((ROOT / "results/aggregate/v52/whole_path_status.csv").open())
    }
    records = []
    poses = {}
    for row in population():
        t = row["task"]
        m = read(ROOT / "data/processed/tasks" / t / "metadata.json")
        tool = m["tool"].split("_")[1]
        data = load(ROOT / row["target"])
        lines = (raw / m["source_file"]).read_text(encoding="utf-8-sig").splitlines()
        assert all(
            lines[x["line"] - 1].strip() == x["raw"].strip()
            and m["tool"] == x["tool"]
            and m["wobj"] == x["wobj"]
            for x in m["moves"]
        )
        key = read(OUT / "cad" / ("selection_" + tool + ".json"))["key"] if tool != "0" else "base"
        T = np.array(design["configurations"][key])
        s = data["source_poses"]
        B = data["T_C_B0"]
        obj = data["T_C_O"]
        assert np.array_equal(obj, np.eye(4))
        ref = [pose_matrix(f) @ data["T_F_TCP"] for f in data["target"]]
        assert max(abs(B @ f - pose_matrix(x)).max() for f, x in zip(ref, s)) < 1e-8
        j = len(s) // 2
        poses[t] = s[j]
        tcp = pose_matrix(s[j])
        a = tcp[:3, 2]
        axis = tcp[:3, :3] @ T[:3, :3].T[:, 2]
        base = B[:3, 3] + B[:3, 0] * data["external_axis_m"][j]
        direction = tcp[:3, 3] - base
        reach = np.linalg.norm(direction)
        direction = direction / reach
        records.append(
            dict(
                task=t,
                tool=tool,
                robot=t[:3],
                old=prior[t],
                n=len(s),
                programmed=len(m["targets"]),
                mid_xyz=s[j, :3].tolist(),
                z_mm=float(s[j, 2] * 1000),
                mid_angle_from_horizontal_deg=float(np.rad2deg(np.arcsin(a[2]))),
                cross_axis=float(-np.sign(B[1, 3]) * a[1]),
                tcp_x_projection=float(a[0]),
                cross_side=bool(s[j, 1] * B[1, 3] < 0),
                horizontal_region="low_x" if s[j, 0] < 1 else "high_x",
                station_distance_mm=float(reach * 1000),
                axis_station_deg=float(np.rad2deg(np.arccos(a @ direction))),
                new_axis_station_deg=float(np.rad2deg(np.arccos(axis @ direction))),
            )
        )
    stats = []
    for name in ["0", "45", "75"]:
        for station in ["All", "R11", "R12", "R21", "R22", "R12+R22", "R11+R21"]:
            for success in [True, False]:
                group = [
                    x
                    for x in records
                    if x["tool"] == name
                    and (station == "All" or x["robot"] in station.split("+"))
                    and x["old"] == success
                ]
                if not group:
                    continue
                metrics = [
                    "z_mm",
                    "mid_angle_from_horizontal_deg",
                    "cross_axis",
                    "tcp_x_projection",
                    "station_distance_mm",
                    "axis_station_deg",
                    "new_axis_station_deg",
                ]
                stats.append(
                    dict(
                        tool=name,
                        station=station,
                        original_pass=success,
                        n=len(group),
                        opposite_side=sum(r["cross_side"] for r in group),
                        **{"median_" + k: float(np.median([x[k] for x in group])) for k in metrics},
                    )
                )
    pairs = []
    for r in records:
        if r["old"] or r["tool"] != "75":
            continue
        t = r["task"]
        good = [x["task"] for x in records if x["robot"] == r["robot"] and x["old"] and x["tool"] == "75"]
        if good:
            distance = lambda k: np.linalg.norm(poses[t][:3] - poses[k][:3])
            b = min(good, key=distance)
            a = pose_matrix(poses[t])[:3, 2]
            z = pose_matrix(poses[b])[:3, 2]
            pairs.append(
                dict(
                    failed=t,
                    passed=b,
                    midpoint_separation_mm=float(distance(b) * 1000),
                    axis_difference_deg=float(np.degrees(np.arccos(a @ z))),
                    frame_difference_deg=float(np.degrees(angular_distance(poses[t][3:], poses[b][3:]))),
                )
            )
    write(OUT / "cohort.json", dict(modules=modules, windows=records, stats=stats, matched=pairs))
    print(modules)
    for r in stats:
        if r["tool"] == "75" and r["station"] in ["All", "R12+R22", "R11+R21"]:
            print(r)
    print(pairs)


if __name__ == "__main__":
    main()
