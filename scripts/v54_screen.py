"""Measure fixed-distance and process orientation sensitivity on immutable process targets."""

import argparse
import multiprocessing as mp
from itertools import product

from v5_common import read, write
from v54_geometry import OUT, V53, Geometry, history, model_tool, original

PRIORITY = ("R12_W007", "R12_W008", "R21_W003", "R22_W018", "R22_W019")
DISTANCES = (40, 50, 60, 70, 80, 90, 100, 110, 120, 140, 160, 180)
SPINS = (
    0.0,
    -0.075,
    0.075,
    -7.5,
    7.5,
    -15.0,
    15.0,
    -30.0,
    30.0,
    -60.0,
    60.0,
    -90.0,
    90.0,
    -120.0,
    120.0,
    -150.0,
    150.0,
    180.0,
)
NEAR = [-5.0, 5.0, -10.0, 10.0]


def config(args):
    return "_".join(f"{value:g}" for value in args)


def evaluate(job):
    t, settings, full = job
    d, s, tilt, drag = settings
    path = OUT / ("fixed" if full else "sensitivity") / t / (config(settings) + ".json")
    if path.exists():
        return t, settings, read(path)["minimum_mm"]
    x = original(entries[t])
    name = entries[t]["config"].split("_")[-1]
    geometry.base(x["T_C_B0"])
    refs = x["nominal_tcp_target"][x["node_indices"]]
    # Geometric upper bound on whole-window feasibility from reference nodes.
    dist = geometry.targets(refs, model_tool(name, d), s, tilt, drag)
    per_node = dist.min(axis=1)
    r = dict(
        task=t,
        tool=name,
        distance_mm=d,
        spin_deg=s,
        tilt_deg=tilt,
        drag_deg=drag,
        minimum_mm=float(per_node.min() * 1000),
        witness_node=int(per_node.argmin()),
        nodes=len(refs),
        intersects=int((per_node <= 0).sum()),
        under_margin=int((per_node <= 0.020).sum()),
        node_minima_mm=(per_node * 1000).tolist(),
    )
    write(path, r)
    return t, settings, r["minimum_mm"]


def tasks():
    hard = []
    for t in entries:
        name = entries[t]["config"]
        prior = read(V53 / "uniform/validation" / name / t / "gun.json")
        if prior["lower_mm"] <= 20:
            hard.append(t)
    for t, d in product(PRIORITY, DISTANCES):
        yield (t, (d, 0.0, 0.0, 0.0), True)
    # Begin the difficult pose diagnosis while most workers screen fixed distances.
    for t, s in product(PRIORITY, SPINS[1:]):
        yield (t, (80, s, 0.0, 0.0), False)
    for t, d in product(entries, DISTANCES):
        if t not in PRIORITY:
            yield (t, (d, 0.0, 0.0, 0.0), True)
    for t, s in product(hard, SPINS[1:]):
        if t not in PRIORITY:
            yield (t, (80, s, 0.0, 0.0), False)


def main():
    global geometry, entries
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers", type=int, default=28)
    parser.add_argument("--followup", action="store_true")
    args = parser.parse_args()
    entries = history()
    if args.followup:
        jobs = []
        for t in PRIORITY:
            screen = [read(p) for p in (OUT / "sensitivity" / t).glob("*.json")]
            selected = sorted(screen, key=lambda r: -r["minimum_mm"])[:5]
            jobs += [
                (t, (d, r["spin_deg"], 0.0, 0.0), False)
                for d, r in product((60, 100, 120, 140, 160), selected)
            ]
            jobs += [
                (t, (d, r["spin_deg"], angle if k == 0 else 0.0, angle if k == 1 else 0.0), False)
                for d, r, angle, k in product((80, 120), selected[:2], NEAR, range(2))
            ]
        flag = "followup_done.json"
    else:
        jobs = list(tasks())
        flag = "screen_done.json"
    geometry = Geometry()
    with mp.get_context("fork").Pool(args.workers) as pool:
        for result in pool.imap_unordered(evaluate, jobs, chunksize=1):
            print(*result, flush=True)
    write(OUT / flag, dict(jobs=len(jobs)))


if __name__ == "__main__":
    main()
