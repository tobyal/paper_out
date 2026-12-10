"""Refine the angular search on the mirrored door-window collision witnesses."""

import multiprocessing as mp
from itertools import product

import numpy as np
from v5_common import read, write
from v54_geometry import OUT, Geometry, history, model_tool, original
from v54_pose import frames

TASKS = ("R12_W008", "R22_W019")
DISTANCES = (80, 110, 140, 180)


def measure(refs, tool, angles, indices):
    flanges = frames(refs, angles)[indices] @ np.linalg.inv(tool)
    minima = []
    for tf in flanges:
        geometry.place(tf)
        minima.append(1000 * geometry.distances(geometry.scene.cars + geometry.scene.lods).min())
    return min(minima)


def screening(job):
    t, d = job
    f = OUT / "door_probe" / f"{t}_{d}.json"
    if f.exists():
        return read(f)
    x = original(entries[t])
    refs = x["nominal_tcp_target"][x["node_indices"]]
    geometry.base(x["T_C_B0"])
    tool = model_tool("0", d)
    node_count = len(refs)
    js = [0, node_count // 2, node_count - 1]
    grid = [[0.0, 0.0]] + [
        [r * np.cos(a), r * np.sin(a)]
        for r in [2.5, 5.0, 7.5, 10.0]
        for a in np.arange(16) * 2 * np.pi / 16
    ]
    values = []
    for angle, (tilt, drag) in product(np.arange(-180.0, 180.0, 15.0), grid):
        param = [angle, tilt, drag]
        d0 = measure(refs, tool, param, js)
        values.append((d0, param))
    candidates = []
    tested = 0
    for score, param in sorted(values, reverse=True):
        if score <= 0.0 or len(candidates) >= 16:
            break
        full = measure(refs, tool, param, np.arange(node_count))
        tested += 1
        candidates.append(
            dict(
                sampled_witness_min_mm=score,
                window_min_mm=full,
                spin_deg=param[0],
                tilt_deg=param[1],
                drag_deg=param[2],
            )
        )
    row = dict(
        task=t,
        distance_mm=d,
        witness_nodes=js,
        grid_size=len(values),
        best_witness_mm=max(v[0] for v in values),
        full_screen_tested=tested,
        best_full_mm=max((r["window_min_mm"] for r in candidates), default=None),
        candidates=candidates,
    )
    write(f, row)
    return row


def main():
    global geometry, entries
    geometry = Geometry()
    entries = history()
    with mp.get_context("fork").Pool(8) as pool:
        for row in pool.imap_unordered(screening, product(TASKS, DISTANCES)):
            print(row["task"], row["distance_mm"], row["best_witness_mm"], row["best_full_mm"], flush=True)
    write(OUT / "door_probe_done.json", dict(windows=len(TASKS), distances=list(DISTANCES)))


if __name__ == "__main__":
    main()
