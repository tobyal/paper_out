"""Summarize process-screen, ray and failure evidence without publishing poses or meshes."""

from collections import Counter

import numpy as np
from v5_common import load, read, write
from v54_geometry import OUT
from v54_policy import PUBLIC, table

PRIORITY = ("R12_W007", "R12_W008", "R21_W003", "R22_W018", "R22_W019")
PARTS = ("frame", "lower", "doors")


def rays():
    samples = [h for file in (OUT / "rays").glob("*.json") for h in read(file)["hits"]]
    nearest = np.array([min(h, key=lambda a: abs(a[0]))[0] for h in samples if h])
    total = dict(
        nodes=len(samples),
        intercepts=len(nearest),
        nearest_abs_median_mm=float(np.median(abs(nearest))),
        nearest_signed_median_mm=float(np.median(nearest)),
        within_5_mm=int(sum(abs(nearest) <= 5)),
        within_20_mm=int(sum(abs(nearest) <= 20)),
    )
    for distance in (80, 180):
        first = [next((a for a in h if a[0] >= -distance), None) for h in samples]
        total[str(distance)] = dict(
            intercepts=sum(bool(x) for x in first), before_reference=sum(h[0] < -0.1 for h in first if h)
        )
    write(PUBLIC / "ray_summary.json", total)
    selects = read(OUT / "selections.json")["expanded_process"]
    rows = []
    for t, row in selects.items():
        if row.get("kind") != "tilt_drag":
            continue
        f = OUT / "rays_adjusted" / t / (row["key"] + ".json")
        x = read(f)
        assert x["command_sha256"] == row["digest"]
        original = read(OUT / "rays" / (t + ".json"))
        new = x["first"]
        before = [next((a for a in h if a[0] >= -row["distance_mm"]), None) for h in original["hits"]]
        assert len(new) == len(before)
        matched = [(i, j) for i, j in zip(before, new) if i and j]
        rows.append(
            dict(
                task=t,
                nodes=len(new),
                hits=sum(bool(a) for a in new),
                different_first_part=sum(i[1] != j[1] for i, j in matched),
                original_hit_missing=sum(i is not None and j is None for i, j in zip(before, new)),
                adjusted_first_before_reference=sum(a[0] < -0.1 for a in new if a),
                median_first_mm=float(np.median([a[0] for a in new if a])) if any(new) else None,
            )
        )
    if rows:
        table("adjusted_ray_summary", rows)


def main():
    rays()
    options = []
    for f in sorted((OUT / "options").glob("*/*.json")):
        r = read(f)
        for o in r["settings"]:
            options.append(dict(task=r["task"], phase=r["phase"], distance_mm=r["distance_mm"], **o))
    table("orientation_sensitivity", options)
    probes = []
    for f in sorted((OUT / "door_probe").glob("*.json")):
        r = read(f)
        probes.append(
            {
                k: "/".join(map(str, v)) if k == "witness_nodes" else v
                for k, v in r.items()
                if k != "candidates"
            }
        )
    table("door_sensitivity", probes)
    selected = read(OUT / "selections.json")
    rows = []
    for label, group in selected.items():
        for t, entry in group.items():
            if not entry["full"] or t in PRIORITY:
                link_parts = []
                p = OUT / "verified" / t / entry.get("key", "") / "gun.json"
                if label.startswith("expanded") and p.exists() and entry.get("gun_hits", 0):
                    g = read(p)
                    for i, count in enumerate(g["hit_queries"][:6]):
                        if count:
                            link_parts.append(("source" if i < 3 else "LOD") + "_" + PARTS[i % 3])
                rows.append(
                    dict(
                        campaign=label,
                        task=t,
                        failure=entry["failure"],
                        full=entry["full"],
                        gun_mm=entry.get("gun_mm"),
                        gun_min_mm=entry.get("gun_min_mm"),
                        gun_self_mm=entry.get("gun_self_mm"),
                        gun_hits=entry.get("gun_hits"),
                        parts="/".join(link_parts),
                        kind=entry.get("kind"),
                        states=entry.get("states"),
                    )
                )
    table("failure_diagnosis", rows)
    verified = read(OUT / "v53_preservation.json")
    model = load(OUT / "isaac_gun.npz")
    assert len(model["triangles"]) == 104377
    evidence = dict(
        v53_files=verified["files"],
        tests=(OUT / "tests.log").read_text().splitlines()[-1],
        distinct_new_replays=read(OUT / "isaac/new_session/completed.json")["tasks"],
        baseline_replays=read(OUT / "isaac/base_session/completed.json")["tasks"],
        plans=Counter(t["method"] for t in selected["expanded_process"].values() if t.get("method")),
    )
    write(PUBLIC / "verification.json", evidence)


if __name__ == "__main__":
    main()
