"""Filter spin and small tilt/drag candidates with the full fixed CAD assembly."""

import argparse
import multiprocessing as mp
import time

import numpy as np
from v5_common import read, write
from v54_geometry import OUT, Geometry, history, model_tool, original
from v54_pose import frames
from v54_screen import PRIORITY, SPINS

ORIENTATIONS = [(s, 0.0, 0.0) for s in SPINS]
TILTS = [(spin, alt, 0.0) for spin in (0.0, -30.0, 30.0, -90.0, 90.0) for alt in (-5.0, 5.0, -10.0, 10.0)]
TILTS += [(spin, 0.0, alt) for spin in (0.0, -30.0, 30.0) for alt in (-5.0, 5.0, -10.0, 10.0)]


def screen(job):
    t, distance, tilt_allowed = job
    key = f"{distance:g}" + ("_tilt" if tilt_allowed else "_spin")
    p = OUT / "options" / t / (key + ".npz")
    if p.exists():
        return t, key
    entry = entries[t]
    x = original(entry)
    refs = x["nominal_tcp_target"][x["node_indices"]]
    tool = model_tool(entry["config"].split("_")[-1], distance)
    choices = TILTS if tilt_allowed else ORIENTATIONS
    poses = []
    values = []
    geo.base(x["T_C_B0"])
    for setting in choices:
        mats = frames(refs, setting)
        flanges = mats @ np.linalg.inv(tool)
        row = []
        for tf in flanges:
            geo.place(tf)
            row.append(geo.distances(geo.scene.cars + geo.scene.lods).min() * 1000)
        poses.append(mats)
        values.append(row)
    p.parent.mkdir(parents=True, exist_ok=True)
    temporary = p.with_suffix(".tmp.npz")
    np.savez_compressed(
        temporary,
        frames=np.array(poses),
        distances_mm=np.array(values),
        parameters=np.array(choices),
        source_sha256=entry["reference_sha256"],
    )
    temporary.replace(p)
    val = np.array(values)
    write(
        p.with_suffix(".json"),
        dict(
            task=t,
            distance_mm=distance,
            phase=key,
            nodes=len(refs),
            covered_nodes_20=int((val.max(0) > 20).sum()),
            best_constant_mm=float(val.min(1).max()),
            best_nodewise_upper_mm=float(val.max(0).min()),
            settings=[
                dict(spin=float(s), tilt=float(a), drag=float(b), minimum_mm=float(m))
                for (s, a, b), m in zip(choices, val.min(1))
            ],
        ),
    )
    return t, key


def main():
    global entries, geo
    p = argparse.ArgumentParser()
    p.add_argument("--workers", type=int, default=15)
    p.add_argument("--selected-only", action="store_true")
    args = p.parse_args()
    entries = history()
    geo = Geometry()
    with mp.get_context("fork").Pool(args.workers) as pool:
        if not args.selected_only:
            jobs = [(t, d, False) for d in (110, 140, 180) for t in PRIORITY]
            for result in pool.imap_unordered(screen, jobs):
                print("PILOT", *result, flush=True)
        while not (OUT / "policy.json").exists():
            time.sleep(4)
        policy = read(OUT / "policy.json")["primary"]
        jobs = []
        for t, entry in entries.items():
            d = policy[entry["config"].split("_")[-1]]
            old = read(OUT / "fixed" / t / (f"{d:g}_0_0_0.json"))
            if old["minimum_mm"] <= 21.0:
                jobs.append((t, d, False))
        for result in pool.imap_unordered(screen, jobs):
            print("SPIN", *result, flush=True)
        for result in pool.imap_unordered(
            screen,
            [
                (t, d, True)
                for t, d, _ in jobs
                if read(OUT / "options" / t / (f"{d:g}_spin.json"))["covered_nodes_20"]
                < read(OUT / "options" / t / (f"{d:g}_spin.json"))["nodes"]
            ],
        ):
            print("TILT", *result, flush=True)
    write(OUT / "options_done.json", dict(tasks=len(jobs)))


if __name__ == "__main__":
    main()
