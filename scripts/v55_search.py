"""DIRECT searches every reference node, followed by active-plane refinement and box exclusion."""

import argparse
import heapq
import itertools
import multiprocessing as mp
import time

import numpy as np
from scipy.optimize import direct, minimize
from v5_common import ROOT, load, read, sha, write
from v55_clearance import SearchMeshes
from v55_model import HARD, OUT, V54, Process, rotation_distance, row_data

MODES = {
    "fixed180": ((180.0, 180.0), 10.0),
    "variable": ((40.0, 180.0), 10.0),
    "tilt15": ((40.0, 180.0), 15.0),
    "tilt20": ((40.0, 180.0), 20.0),
}


def seeds(task, j, mode):
    r = previous[task]
    a = load(ROOT / r["command"])
    nominal = a["process_parameters"][j]
    distances = [180.0] if mode == "fixed180" else [40.0, 65.0, 90.0, 115.0, 140.0, 165.0, 180.0]
    for d in distances:
        yield np.r_[d, nominal]
        for k in (-180.0, -120.0, -60.0, 0.0, 60.0, 120.0, 180.0):
            yield np.r_[d, k, 0.0, 0.0]
    if mode.startswith("tilt"):
        for name in ("variable", "fixed180"):
            f = OUT / "nodes" / name / task / f"{j:02d}.npz"
            if f.exists():
                yield from load(f)["candidates"][:10, :4]


def optimize(job, *, root=None, process=None, meshes=None, seed_factory=None):
    mode, task, j, maxfun = job
    (dlo, dhi), tilt_max = MODES[mode]
    p = processes[task] if process is None else process
    geo_model = geo if meshes is None else meshes
    make_seeds = seeds if seed_factory is None else seed_factory
    f = (OUT if root is None else root) / "nodes" / mode / task / f"{j:02d}.json"
    if f.exists():
        return read(f)
    start = time.perf_counter()
    samples = {}
    active = []
    stats = {"survey": 0, "direct": 0, "polish": 0, "active": 0}
    origin = 0.0

    def exact(x, stage, details=False):
        x = np.array(x, float)
        if x[0] < dlo - 1e-9 or x[0] > dhi + 1e-9:
            return -0.05 - max(dlo - x[0], x[0] - dhi) * 0.001
        if np.linalg.norm(x[2:]) > tilt_max + 1e-9:
            return -0.050 - (np.linalg.norm(x[2:]) - tilt_max) * 0.001
        x[1] = rotation_distance(x[1], origin)
        key = tuple(np.round(x, 9))
        if not details and key in samples:
            return samples[key][1]
        d, tf, witness = geo_model.query(p, j, x, details=details)
        value = d
        if d == 0.0 and active:
            value = 0.4 * min(geo_model.proxy(tf, active), 0.0)
        if details and d == 0.0:
            planes = geo_model.active_planes(tf, witness)
            if planes:
                value = 0.4 * min(geo_model.proxy(tf, planes), 0.0)
        samples[key] = (d, value, stage)
        stats[stage] += 1
        return value

    for x in make_seeds(task, j, mode):
        exact(x, "survey")
    before = max(v[0] for v in samples.values())
    bounds = [(dlo, dhi), (-180.0, 180.0), (-tilt_max, tilt_max), (-tilt_max, tilt_max)]
    variable = np.array([a != b for a, b in bounds])
    low = np.array([a for a, b in bounds])

    def expand(y):
        x = low.copy()
        x[variable] = y
        return x

    def obj(y):
        return -exact(expand(y), "direct", details=True)

    solution = direct(
        obj,
        [bounds[k] for k in np.flatnonzero(variable)],
        maxfun=maxfun,
        maxiter=maxfun,
        len_tol=1e-5,
        locally_biased=False,
    )
    by_score = sorted(samples, key=lambda x: (-samples[x][0], -samples[x][1], np.linalg.norm(x[2:])))
    # True distance remains the acceptance objective. Local planes provide a
    # direction only in plateaus of zero unsigned distance.
    starts = []
    for x in by_score:
        if any(np.linalg.norm((np.asarray(x) - y) / [20.0, 30.0, 5.0, 5.0]) < 0.5 for y in starts):
            continue
        starts.append(np.asarray(x))
        if len(starts) == 5:
            break
    for x in starts:
        d, tf, w = geo_model.query(p, j, x, details=True)
        if d == 0.0:
            for _ in range(2):
                active[:] = geo_model.active_planes(tf, w)
                if not active:
                    break

                def local_proxy(y):
                    k = expand(y)
                    if k[0] < dlo or k[0] > dhi or np.linalg.norm(k[2:]) > tilt_max + 1e-9:
                        return 0.050
                    F = p.flange(j, k, world=True) @ geo_model.rig
                    return -geo_model.proxy(F, active)

                co = minimize(
                    local_proxy,
                    x[variable],
                    method="COBYLA",
                    bounds=[bounds[k] for k in np.flatnonzero(variable)],
                    constraints=[
                        {"type": "ineq", "fun": lambda y: tilt_max - np.linalg.norm(expand(y)[2:])}
                    ],
                    options={"maxiter": 32, "rhobeg": 1.5, "tol": 1e-4},
                )
                candidate = expand(co.x)
                exact(candidate, "active", details=True)
                if not dlo <= candidate[0] <= dhi or np.linalg.norm(candidate[2:]) > tilt_max + 1e-9:
                    break
                d, tf, w = geo_model.query(p, j, candidate, details=True)
                x = candidate
                if d > 0.0:
                    break
        active.clear()
        if exact(x, "polish") > 0:
            minimize(
                lambda y: -exact(expand(y), "polish"),
                x[variable],
                method="COBYLA",
                bounds=[bounds[k] for k in np.flatnonzero(variable)],
                constraints=[{"type": "ineq", "fun": lambda y: tilt_max - np.linalg.norm(expand(y)[2:])}],
                options={"maxiter": 48, "rhobeg": 1.5, "tol": 1e-4},
            )
    # Include dense neighborhoods around optima but keep multiple orientation branches.
    pool = []
    for x in sorted(samples, key=lambda x: (-samples[x][0], -samples[x][1])):
        y = np.array(x)
        if len(pool) > 3 and any(
            np.linalg.norm(np.r_[y[0] - q[0], rotation_distance(y[1], q[1]), y[2:] - q[2:4]] / [6, 7, 2, 2])
            < 1
            for q in pool
        ):
            continue
        pool.append(np.r_[y, samples[x][0] * 1000.0])
        if len(pool) == 100:
            break
    best = pool[0]
    f.parent.mkdir(parents=True, exist_ok=True)
    fp = f.with_suffix(".npz")
    np.savez_compressed(
        fp, candidates=np.array(pool), evaluations=np.array([np.r_[k, v[:2]] for k, v in samples.items()])
    )
    info = dict(
        task=task,
        mode=mode,
        node=j,
        raw_node=int(j in p.data["original_sample_indices"]),
        seed_best_mm=before * 1000,
        best_mm=float(best[-1]),
        best_parameters=best[:4].tolist(),
        candidate_count=len(pool),
        counts=stats,
        direct_nfev=int(solution.nfev),
        direct_status=int(solution.status),
        locally_recovered=sum(v[0] > 0 and v[2] == "active" for v in samples.values()),
        seconds=time.perf_counter() - start,
        sha256=sha(fp),
    )
    write(f, info)
    return info


def certify(job, destination=None, position_slack_mm=0.0, orientation_slack_deg=0.0):
    mode, task, j, limit = job
    bounds, tilt = MODES[mode]
    process = processes[task]
    root = destination if destination is not None else OUT / "certificates"
    p = root / mode / task / f"{j:02d}.json"
    if p.exists():
        return read(p)
    start = time.perf_counter()
    vertices = geo.vertices_tip[task]
    radius = max(np.linalg.norm(vertices - [0.0, 0.0, d * 0.001], axis=1).max() for d in bounds)
    slack = position_slack_mm * 0.001 + 2.0 * radius * np.sin(np.deg2rad(orientation_slack_deg) / 2.0)
    serial = itertools.count()
    low = np.array([bounds[0], -180.0, -tilt, -tilt])
    high = np.array([bounds[1], 180.0, tilt, tilt])
    todo = [(-np.inf, next(serial), low, high)]
    examined = pruned = outside = 0
    maximum_pruned = 0.0
    ray_witnesses = 0
    leaf = []
    resolved = []
    best_observed = 0.0
    while todo and examined < limit:
        priority, _, a, b = heapq.heappop(todo)
        # The full box includes only the part of the tilt square inside the disk.
        nearest = np.maximum(a[2:], np.minimum(0.0, b[2:]))
        if np.linalg.norm(nearest) > tilt + 1e-10:
            outside += 1
            resolved.append((a, b, 0.0, 1))
            continue
        mid = (a + b) * 0.5
        half = (b - a) * 0.5
        center, upper, witness = geo.bound(process, j, mid, half, ceiling=0.020 - slack)
        upper += slack
        examined += 1
        ray_witnesses += int(witness is not None)
        if upper < 0.020:
            pruned += 1
            resolved.append((a, b, upper, 0))
            maximum_pruned = max(maximum_pruned, upper)
            continue
        if np.linalg.norm(mid[2:]) <= tilt + 1e-9:
            best_observed = max(best_observed, center)
        if center > 0.020 and np.linalg.norm(mid[2:]) <= tilt:
            if geo.query(process, j, mid)[0] > 0.020:
                leaf.append((a, b, upper))
                break
        width = (b - a) * np.array([0.001, 0.0015, 0.009, 0.009])
        i = int(np.argmax(width))
        aa, bb = a.copy(), b.copy()
        aa[i] = bb[i] = mid[i]
        heapq.heappush(todo, (-upper, next(serial), a, bb))
        heapq.heappush(todo, (-upper, next(serial), aa, b))
    unresolved = leaf + [(a, b, -prior) for prior, _, a, b in todo]
    dimension = (high - low) > 0
    covered = sum(
        float(np.prod((b - a)[dimension] / (high - low)[dimension])) for a, b, *_ in (resolved + unresolved)
    )
    assert abs(covered - 1.0) < 1e-10
    p.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        p.with_suffix(".npz"),
        lo=np.array([a for a, _, _ in unresolved]),
        hi=np.array([b for _, b, _ in unresolved]),
        upper=np.array([u for *_, u in unresolved]),
        resolved_lo=np.asarray([a for a, *_ in resolved]),
        resolved_hi=np.asarray([b for a, b, *_ in resolved]),
        resolved_upper=np.asarray([u for a, b, u, i in resolved]),
        outside_disk=np.asarray([i for a, b, u, i in resolved], dtype=bool),
    )
    info = dict(
        mode=mode,
        task=task,
        node=j,
        examined=examined,
        pruned=pruned,
        outside_disk=outside,
        unresolved=len(unresolved),
        witness_queries=ray_witnesses,
        certified_below_20=not unresolved,
        maximum_pruned_upper_mm=maximum_pruned * 1000.0,
        best_feasible_center_door_mm=best_observed * 1000.0,
        seconds=time.perf_counter() - start,
        covered_box_fraction=covered,
        tracking_slack_mm=float(1000.0 * slack),
        box_evidence_sha256=sha(p.with_suffix(".npz")),
    )
    write(p, info)
    return info


def main():
    global processes, previous, geo
    parser = argparse.ArgumentParser()
    parser.add_argument("--workers", type=int, default=18)
    parser.add_argument("--maxfun", type=int, default=440)
    parser.add_argument("--max-boxes", type=int, default=5500)
    parser.add_argument("--modes", nargs="+", choices=list(MODES), default=list(MODES))
    args = parser.parse_args()
    processes = {t: Process(t, row_data(t)[1]) for t in HARD}
    previous = read(V54 / "selections.json")["expanded_process"]
    geo = SearchMeshes(list(processes.values()))
    with mp.get_context("fork").Pool(args.workers) as pool:
        for mode in args.modes:
            node_jobs = [
                (mode, t, j, args.maxfun) for t, p in processes.items() for j in range(len(p.reference))
            ]
            results = list()
            for row in pool.imap_unordered(optimize, node_jobs):
                results.append(row)
                print(
                    "NODE",
                    mode,
                    row["task"],
                    row["node"],
                    round(row["best_mm"], 3),
                    row["counts"],
                    flush=True,
                )
            write(OUT / f"nodes_done_{mode}.json", dict(nodes=len(results)))
            if mode in ("fixed180", "variable"):
                chosen = []
                for t in HARD:
                    group = sorted((r for r in results if r["task"] == t), key=lambda r: r["best_mm"])
                    chosen += [
                        (mode, t, r["node"], args.max_boxes) for r in group[:2] if r["best_mm"] <= 20.0
                    ]
                # Certificates are independent from the node optimizers and can be scheduled after the sweep.
                write(OUT / f"certificate_jobs_{mode}.json", dict(jobs=chosen))
        job_lists = [OUT / f"certificate_jobs_{mode}.json" for mode in args.modes]
        jobs = [tuple(job) for path in job_lists if path.exists() for job in read(path)["jobs"]]
        for row in pool.imap_unordered(certify, jobs):
            print("CERTIFICATE", row, flush=True)
    write(OUT / "search_done.json", dict(modes=args.modes))


if __name__ == "__main__":
    main()
