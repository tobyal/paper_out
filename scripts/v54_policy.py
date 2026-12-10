"""Rank whole-cohort distance hypotheses and record ray occlusion diagnostics."""

import argparse
import csv
from itertools import product

import numpy as np
from v5_common import ROOT, read, write
from v54_geometry import OUT, V53, history
from v54_screen import DISTANCES

PUBLIC = ROOT / "results/aggregate/v54"
ROBUST = 21.0
TOOLS = ("0", "45", "75")


def table(filename, rows):
    PUBLIC.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with (PUBLIC / (filename + ".csv")).open("w", newline="") as stream:
        w = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def ranked(group, distances):
    return max(
        distances,
        key=lambda d: (
            group[d]["retained"],
            group[d]["over_21_mm"],
            group[d]["over_20_mm"],
            group[d]["p10_clearance_mm"],
            group[d]["minimum_mm"],
            -abs(d - 80),
            -d,
        ),
    )


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--preview", action="store_true")
    args = p.parse_args()
    entries = history()
    old = {
        t: read(V53 / "uniform/validation" / e["config"] / t / "gun.json")["lower_mm"] > 20
        for t, e in entries.items()
    }
    screens = {}
    for d, t in product(DISTANCES, entries):
        path = OUT / "fixed" / t / (str(d) + "_0_0_0.json")
        if path.exists():
            screens[d, t] = read(path)
    if args.preview:
        print("completed", len(screens), "of", len(entries) * len(DISTANCES))
        for name in TOOLS:
            cohort = [t for t, e in entries.items() if e["config"] == "common_" + name]
            for d in DISTANCES:
                rows = [screens[d, t] for t in cohort if (d, t) in screens]
                print(
                    name,
                    d,
                    len(rows),
                    sum(r["minimum_mm"] > 21 for r in rows),
                    sum(r["minimum_mm"] == 0 for r in rows),
                )
        return
    assert len(screens) == len(entries) * len(DISTANCES)
    ray = {t: read(OUT / "rays" / (t + ".json")) for t in entries}
    sensitivity = []
    for (d, t), row in screens.items():
        # Negative values are behind the programmed reference along the forward spray axis.
        cast = [[(v, part) for v, part in hits if v >= -d - 1e-5] for hits in ray[t]["hits"]]
        arrays = [hits[0][0] for hits in cast if hits]
        hidden = 0
        for hits, visible in zip(ray[t]["hits"], cast):
            if hits and visible:
                nearest = min(hits, key=lambda a: abs(a[0]))
                hidden += int(
                    nearest[0] >= -d and (nearest[0] - visible[0][0]) > 1.0 and nearest[1] != visible[0][1]
                )
        sensitivity.append(
            dict(
                **{k: v for k, v in row.items() if k != "node_minima_mm"},
                prior_interval_20=old[t],
                ray_hits=len(arrays),
                ray_cross_part_occluded=hidden,
                ray_first_before_reference=sum(x < -0.1 for x in arrays),
                ray_min_first_signed_mm=min(arrays, default=None),
                ray_max_first_signed_mm=max(arrays, default=None),
            )
        )
    table("fixed_distance_tasks", sensitivity)
    summary = []
    for name in ("all", *TOOLS):
        for d in DISTANCES:
            rows = [
                r for r in sensitivity if r["distance_mm"] == d and (name == "all" or r["tool"] == name)
            ]
            distances = [r["minimum_mm"] for r in rows]
            summary.append(
                dict(
                    tool=name,
                    distance_mm=d,
                    windows=len(rows),
                    intersections=sum(v <= 0 for v in distances),
                    over_20_mm=sum(v > 20 for v in distances),
                    over_21_mm=sum(v > ROBUST for v in distances),
                    retained=sum(r["minimum_mm"] > 20 and r["prior_interval_20"] for r in rows),
                    minimum_mm=min(distances),
                    p10_clearance_mm=float(np.percentile(distances, 10)),
                    ray_cross_part_occluded=sum(r["ray_cross_part_occluded"] for r in rows),
                )
            )
    table("fixed_distance_sweep", summary)

    def group(name):
        return {r["distance_mm"]: r for r in summary if r["tool"] == name}

    # 40–80 mm are exploratory values previously tested. >80 is an explicitly extended range.
    short = [d for d in DISTANCES if d <= 80]
    policy = dict(
        common_short=ranked(group("all"), short),
        common_expanded=ranked(group("all"), DISTANCES),
        per_head_short={t: ranked(group(t), short) for t in TOOLS},
        per_head_expanded={t: ranked(group(t), DISTANCES) for t in TOOLS},
    )
    policy["primary"] = policy["per_head_expanded"]
    policy["criterion"] = (
        "preserve prior passes then maximize 21 mm and 20 mm pass counts then increase lower-tail clearance"
    )
    write(OUT / "policy.json", policy)
    print(policy)


if __name__ == "__main__":
    main()
