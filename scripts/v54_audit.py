"""Check gun/vehicle and gun/non-mounting arm links over actual linear joint intervals."""

import argparse
import multiprocessing as mp
from collections import Counter

import numpy as np
from v5_common import read, sha, write
from v54_geometry import MARGIN, OUT, SELF_PAIRS, Geometry, history, original


def interval(q, query, reach, margin):
    records = []
    leaves = []
    thresholds = np.broadcast_to(margin, (len(reach),))

    def evaluate(j, alpha, state):
        d = query(state)
        records.append((j, alpha, d))
        return d

    def visit(j, a, b, x, y, da, db, depth=0):
        seen = np.minimum(da, db)
        lower = np.maximum(0.0, seen - 0.5 * (reach @ np.abs(y - x)) - 1e-9)
        separated = (lower > thresholds) | ((seen <= thresholds) & (lower > 0))
        hit = seen <= 0
        if np.all(separated | hit) or depth == 12:
            leaves.append((lower, ~(separated | hit)))
            return
        u, mid = (a + b) * 0.5, (x + y) * 0.5
        dm = evaluate(j, u, mid)
        visit(j, a, u, x, mid, da, dm, depth + 1)
        visit(j, u, b, mid, y, dm, db, depth + 1)

    nodes = [evaluate(i, 0.0, s) for i, s in enumerate(q)]
    for j, (a, b) in enumerate(zip(q, q[1:])):
        visit(j, 0.0, 1.0, a, b, nodes[j], nodes[j + 1])
    D = np.asarray([d for _, _, d in records])
    lower = np.min([a for a, _ in leaves], axis=0) if leaves else D[0]
    undecided = np.sum([u for _, u in leaves], axis=0) if leaves else np.zeros(D.shape[1], dtype=int)
    k, c = np.unravel_index(D.argmin(), D.shape)
    report = dict(
        sample_min_mm=(D.min(0) * 1000).tolist(),
        lower_mm=(lower * 1000).tolist(),
        hit_queries=(D <= 0).sum(0).tolist(),
        unresolved=np.sum(undecided).item(),
        queries=len(D),
        states=len(q),
        minimum_pair=int(c),
        witness_segment=int(records[k][0]),
        witness_alpha=records[k][1],
    )
    return report, np.asarray([(j, a, *d) for j, a, d in records])


def has_all_clear(r, margin):
    return sum(r["hit_queries"]) == 0 and r["unresolved"] == 0 and min(r["lower_mm"]) > margin


def audit(x, env=True):
    q = x["q"]
    if env:
        geometry.base(x["T_C_B0"])
        env_reach = np.repeat(geometry.reach[None], 6, axis=0)
        reach = np.vstack((env_reach, geometry.self_reach))
        margins = np.r_[np.repeat(MARGIN, 6), np.zeros(len(SELF_PAIRS))]
    else:
        reach = geometry.self_reach
        margins = 0.0

    def check(s):
        ev, arm = geometry.state(s, include_env=env)
        return np.r_[ev, arm]

    r, arrays = interval(q, check, reach, margins)
    return r, arrays


def original_task(t):
    entry = entries[t]
    p = OUT / "baseline_self" / t
    if (p / "result.json").exists():
        assert read(p / "result.json")["command_sha256"] == entry["reference_sha256"]
        return t, read(p / "result.json")["passed"]
    x = original(entry)
    r, arrays = audit(x, env=False)
    p.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(p / "queries.npz", samples=arrays)
    r.update(
        command_sha256=entry["reference_sha256"],
        passed=has_all_clear(r, 0.0),
        pairs=list(SELF_PAIRS),
        queries_sha256=sha(p / "queries.npz"),
    )
    write(p / "result.json", r)
    return t, r["passed"]


def main():
    global entries, geometry
    p = argparse.ArgumentParser()
    p.add_argument("--workers", type=int, default=10)
    args = p.parse_args()
    entries = history()
    geometry = Geometry(environment=False)
    _, arm, adjacent = geometry.state(np.zeros(7), include_env=False, include_mount=True)
    write(
        OUT / "adjacent_mount.json",
        dict(
            link="link_6",
            relative_constant=True,
            surface_distance_mm=adjacent * 1000,
            zero_pose_nonadjacent_mm=(arm * 1000).tolist(),
        ),
    )
    results = Counter()
    with mp.get_context("fork").Pool(args.workers) as pool:
        for r in pool.imap_unordered(original_task, entries):
            results[str(r[1])] += 1
            print(*r, flush=True)
    write(OUT / "baseline_self_done.json", dict(results))


if __name__ == "__main__":
    main()
