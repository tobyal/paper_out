"""Propagate promising poses between layers and rank them with source-mesh sight lines."""

import argparse
import multiprocessing as mp
import time

import numpy as np
from paper_collision_common import VEHICLE, car_arrays
from scipy.optimize import minimize
from v5_common import load, read, sha, write
from v54_rays import Surface
from v55_clearance import SearchMeshes
from v55_model import HARD, OUT, V54, Process, rotation_distance, row_data
from v55_search import MODES


def ray(p, j, x):
    F = p.reference_frame(j, x, world=True)
    h = sorted(
        (v * 1000, name)
        for name, s in surfaces.items()
        for v in s.query(F[:3, 3], F[:3, 2])
        if v >= -x[0] / 1000.0
    )
    reference = rays[p.task][j]
    part = min(reference, key=lambda a: abs(a[0]))[1] if reference else None
    if not h:
        return (3.0, np.nan, -1, 1)
    gap, label = h[0]
    other = bool(part is not None and label != part)
    risk = abs(gap) * 0.008 + max(-gap, 0.0) * 0.012 + other * 0.45
    return (risk, gap, list(VEHICLE).index(label), int(other))


def different(a, b):
    delta = np.asarray(a) - np.asarray(b)
    delta[1] = rotation_distance(a[1], b[1])
    return np.linalg.norm(delta / [6.0, 6.0, 1.8, 1.8]) > 1.0


def run(job, *, root=None, process=None, meshes=None, ray_cost=None):
    t, mode = job
    p = processes[t] if process is None else process
    geo_model = geo if meshes is None else meshes
    store = OUT if root is None else root
    score_ray = ray if ray_cost is None else ray_cost
    dst = store / "enriched_bounded" / mode / t
    result = dst / "result.json"
    if result.exists():
        return read(result)
    (lo, hi), angle = MODES[mode]
    groups = []
    excluded = 0
    for j in range(len(p.reference)):
        f = store / "nodes" / mode / t / f"{j:02d}.npz"
        assert sha(f) == read(f.with_suffix(".json"))["sha256"]
        raw = load(f)["evaluations"]
        legal = (
            (raw[:, 0] >= lo - 1e-9)
            & (raw[:, 0] <= hi + 1e-9)
            & (np.linalg.norm(raw[:, 2:4], axis=1) <= angle + 1e-9)
        )
        excluded += int((~legal).sum())
        raw = raw[legal, :5].copy()
        raw[:, 4] *= 1000.0
        pool = []
        for opt in sorted(raw, key=lambda y: -y[4]):
            if all(different(opt[:4], a[:4]) for a in pool):
                pool.append(opt)
            if len(pool) == 90:
                break
        assert pool
        groups.append(pool)
    inherited = 0
    attempts = 0
    local = 0
    for sign in (1, -1):
        order = range(1, len(groups)) if sign > 0 else range(len(groups) - 2, -1, -1)
        for j in order:
            forming = groups[j]
            neighbor = sorted(groups[j - sign], key=lambda a: -a[-1])
            seeds = []
            for g in neighbor:
                if all(different(g[:4], s[:4]) for s in seeds):
                    seeds.append(g)
                if len(seeds) >= 9:
                    break
            for seed in seeds:
                x = seed[:4].copy()
                attempts += 1
                d = 1000 * geo_model.query(p, j, x)[0]
                if d > 0:
                    forming.append(np.r_[x, d])
                    inherited += 1
                if d <= 20.3 and seed[-1] > 20.3:
                    # Local trust region around the predecessor helps fill a gap
                    # without creating a discontinuous process state.
                    lb = np.maximum(x - [8.0, 7.0, 2.0, 2.0], [lo, x[1] - 7.0, -angle, -angle])
                    ub = np.minimum(x + [8.0, 7.0, 2.0, 2.0], [hi, x[1] + 7.0, angle, angle])

                    def cost(y):
                        if not lo <= y[0] <= hi or np.linalg.norm(y[2:]) > angle + 1e-8:
                            return 0.020
                        return -geo_model.query(p, j, y)[0] + 0.0001 * np.linalg.norm((y - x) / [8, 7, 2, 2])

                    s = minimize(
                        cost,
                        x,
                        method="COBYLA",
                        bounds=list(zip(lb, ub)),
                        constraints=[{"type": "ineq", "fun": lambda y: angle - np.linalg.norm(y[2:])}],
                        options={"maxiter": 27, "rhobeg": 1.0, "tol": 1e-3},
                    )
                    if np.linalg.norm(s.x[2:]) <= angle + 1e-8 and lo - 1e-8 <= s.x[0] <= hi + 1e-8:
                        val = 1000 * geo_model.query(p, j, s.x)[0]
                        if val > d + 0.01:
                            forming.append(np.r_[s.x, val])
                            local += 1
    dst.mkdir(parents=True, exist_ok=True)
    counts = []
    for j, group in enumerate(groups):
        q = []
        for y in sorted(group, key=lambda x: -x[-1]):
            if y[-1] <= 0 and q:
                continue
            if all(different(y[:4], a[:4]) for a in q):
                q.append(np.r_[y, score_ray(p, j, y[:4])])
            if len(q) == 40:
                break
        np.savez_compressed(dst / f"{j:02d}.npz", candidates=np.array(q))
        counts.append((len(q), sum(int(a[4] > 20) for a in q)))
    record = dict(
        task=t,
        mode=mode,
        neighbor_trials=attempts,
        neighbor_valid=inherited,
        rejected_out_of_bounds=excluded,
        local_insertions=local,
        node_candidate_counts=counts,
    )
    write(result, record)
    return record


def main():
    global processes, geo, surfaces, rays
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    processes = {t: Process(t, row_data(t)[1]) for t in HARD}
    geo = SearchMeshes(list(processes.values()))
    surfaces = {name: Surface(*car_arrays(name)[:2]) for name in VEHICLE}
    rays = {t: read(V54 / "rays" / (t + ".json"))["hits"] for t in HARD}
    with mp.get_context("fork").Pool(args.workers) as pool:
        for mode in MODES:
            while not (OUT / f"nodes_done_{mode}.json").exists():
                time.sleep(3.0)
            for row in pool.imap_unordered(run, [(t, mode) for t in HARD]):
                print(row, flush=True)
    write(OUT / "enrichment_bounded_done.json", dict(tasks=len(HARD)))


if __name__ == "__main__":
    main()
