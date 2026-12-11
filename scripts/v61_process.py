"""Run existing continuous process optimization on live geometry-triggered requests."""
import argparse
import multiprocessing as mp
import time

import numpy as np
from v5_common import load, read, write
from v55_clearance import SearchMeshes
from v55_enrich import run as enrich
from v55_model import Process
from v55_search import MODES, optimize
from v61_common import OUT, POLICY, configuration, task_dir
from v6_common import Target
from v62_timing import Span, clock, enabled, flush, journaled, mark, stage_for

CTX = mp.get_context("fork")


def seeds(task, j, mode):
    (lo, hi), cap = MODES[mode]
    for distance in np.unique([lo, hi, (lo + hi) / 2, np.clip(165., lo, hi)]):
        for spin in np.linspace(-180, 180, 13):
            yield np.array([distance, spin, 0., 0.])
    for spin in np.linspace(-180, 180, 7):
        for tilt, drag in ((cap, 0), (-cap, 0), (0, cap), (0, -cap)):
            yield np.array([hi, spin, tilt, drag])
    for previous in ("fixed180", "variable", "tilt15"):
        if previous == mode:
            break
        f = folder / "nodes" / previous / task / ("%02d.npz" % j)
        if f.exists():
            yield from load(f)["candidates"][:10, :4]


@journaled
def node(work):
    job, queued = work
    mode, task, index, budget = job
    with Span(task, stage_for("process", mode), "process_node_search",
              queued=queued, mode=mode, node=index, direct_budget=budget) as e:
        report = optimize(job, root=folder, process=process, meshes=mesh, seed_factory=seeds)
        e.result(report["best_mm"] > 20., candidates=report["candidate_count"],
                 evaluated=sum(report["counts"].values()), direct_evaluations=report["direct_nfev"],
                 best_mm=report["best_mm"])
    print("PROCESS NODE", report["task"], report["mode"], report["node"], round(report["best_mm"], 3), flush=True)
    return report


@journaled
def worker(row, config, threads):
    global process, folder, mesh
    target = Target(row, config["tools"])
    process = Process(target.task, target.data)
    folder = task_dir(target.task)
    start = time.perf_counter()
    with Span(target.task, "batch", "process_mesh_setup", nodes=target.n):
        mesh = SearchMeshes([process])
    preparation = time.perf_counter() - start
    with CTX.Pool(threads) as pool:
        while not (folder / "selection.json").exists():
            for mode in MODES:
                stage = folder / mode
                request = stage / "search_request.json"
                if not request.exists() or (stage / "ready.json").exists():
                    continue
                phase, task = stage_for("process", mode), target.task
                request_clock = read(request)["submitted_mono_ns"] if enabled() else None
                window = Span(task, phase, "process_window", role="envelope",
                              queued=request_clock, mode=mode, nodes=target.n)
                started = time.perf_counter()
                with Span(task, phase, "process_node_batch", role="envelope", mode=mode,
                          nodes=target.n, workers=threads) as observation:
                    dispatch_clock = clock()[1] if enabled() else None
                    work = [((mode, task, j, POLICY["process_direct_evaluations"]), dispatch_clock)
                            for j in range(target.n)]
                    scan = list(pool.imap_unordered(node, work))
                    observation.result(all(r["best_mm"] > 20. for r in scan),
                                       nodes=len(scan), candidates=sum(r["candidate_count"] for r in scan))
                seconds_scan = time.perf_counter() - started
                started = time.perf_counter()
                # The process optimization objective is geometric. The four
                # optional ray columns carry no weight in this campaign.
                with Span(task, phase, "process_candidate_enrichment", mode=mode,
                          candidates=sum(r["candidate_count"] for r in scan)) as observation:
                    e = enrich((task, mode), root=folder, process=process, meshes=mesh,
                               ray_cost=lambda *a: (0., np.nan, -1, 0))
                    dst = folder / "enriched_bounded" / mode / task
                    for j in range(target.n):
                        data = load(dst / ("%02d.npz" % j))
                        np.savez_compressed(stage / ("layer_%04d.npz" % j), **data)
                    counts = e["node_candidate_counts"]
                    observation.result(all(valid for _, valid in counts), candidates=sum(n for n, _ in counts),
                                       valid_candidates=sum(valid for _, valid in counts))
                write(stage / "ready.json", dict(search_seconds=seconds_scan,
                      crop_preparation_seconds=preparation, enrich_seconds=time.perf_counter()-started,
                      workers=threads, best_node_lower_mm=min(r["best_mm"] for r in scan), counts=e))
                window.result(all(valid for _, valid in counts), nodes=len(counts),
                              covered_nodes=sum(valid > 0 for _, valid in counts))
                window.finish()
                mark(task, phase, "process_window_ready", mode=mode, nodes=len(counts))
                flush()
                preparation = 0.
            time.sleep(2)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--threads", type=int, default=6)
    a = parser.parse_args()
    config = configuration()
    live = {}
    while True:
        remaining = []
        for t, p in list(live.items()):
            if not p.is_alive():
                p.join()
                if p.exitcode != 0:
                    raise RuntimeError(f"Continuous search worker failed for {t}: {p.exitcode}")
                del live[t]
        for row in config["tasks"]:
            t = row["task"]
            dst = task_dir(t)
            if (dst / "selection.json").exists():
                continue
            remaining.append(t)
            needed = any(not f.with_name("ready.json").exists() for f in dst.glob("*/search_request.json"))
            if needed and t not in live and len(live) < a.jobs:
                p = CTX.Process(target=worker, args=(row, config, a.threads))
                p.start()
                live[t] = p
        if not remaining and not live:
            break
        time.sleep(2)
    write(OUT / "process_done.json", dict(tasks=len(config["tasks"])))
    mark(None, "batch", "process_worker_completed", tasks=len(config["tasks"]))
    flush()


if __name__ == "__main__":
    main()
