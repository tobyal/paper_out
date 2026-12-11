"""Build the live simulation queue from this run's verified outputs and summarize."""
import argparse
from collections import Counter, defaultdict
import fcntl
import statistics
import time

from v5_common import ROOT, load, read, sha, write
from v54_replay_assets import task as queue_item
from v55_results import measure
from v6_common import table
from v61_common import GUN, MODES, OUT, configuration, evidence, rel, task_dir
from v62_timing import START_NS, START_MONO_NS, clock, enabled, flush, mark, stage_for


def dispatch(config):
    path = OUT / "replay_queue.json"
    admission = {}
    while True:
        entries = []
        done = 0
        for row in config["tasks"]:
            task = row["task"]
            f = task_dir(task) / "selection.json"
            if not f.exists():
                continue
            done += 1
            selected = read(f)
            cmd = selected["selected"]
            if cmd is None:
                continue
            assert selected["audit"]["passed"]
            e = queue_item(task, cmd["command"], OUT / "isaac" / "tasks" / task)
            assert e["reference_sha256"] == cmd["command_sha256"]
            if enabled():
                phase = stage_for(cmd["source"], cmd["mode"])
                if task not in admission:
                    stamp = clock()
                    admission[task] = stamp[1]
                    mark(task, phase, "isaac_enqueued", at=stamp, key=cmd["key"],
                         selected_mono_ns=selected["selected_mono_ns"])
                e.update(trace_stage=phase, trace_key=cmd["key"], queued_mono_ns=admission[task])
            entries.append(e)
        complete = done == len(config["tasks"])
        state = dict(tasks=entries, complete=complete)
        if not path.exists() or read(path) != state:
            write(path, state)
        flush()
        if complete:
            break
        time.sleep(2)


def planner_stages(folder):
    result = defaultdict(float, read(folder / "core.json")["timings"])
    for f in folder.glob("analytic_*.json"):
        result["analytic_search"] += read(f)["seconds"]
    if (folder / "bound.json").exists():
        result["independent_bound"] += read(folder / "bound.json")["seconds"]
    for mode in MODES:
        if (folder / mode / "planned.json").exists():
            for k, v in read(folder / mode / "planned.json")["timings"].items():
                result[k] += v
        found = folder / mode / "ready.json"
        if found.exists():
            step = read(found)
            for k in ("search_seconds", "crop_preparation_seconds", "enrich_seconds"):
                result[k] += step[k]
    for f in folder.glob("*/audit.json"):
        result["independent_geometry"] += read(f)["seconds"]
    return dict(result)


def quantiles(values):
    if not values:
        return {}
    return dict(min=min(values), median=statistics.median(values),
                p90=statistics.quantiles(values, n=10, method="inclusive")[8] if len(values)>1 else values[0],
                max=max(values))


def recover_replay():
    partial = [p for p in (OUT / "isaac/tasks").glob("*")
               if p.is_dir() and not (p / "validation.json").exists() and any(p.iterdir())]
    if not partial:
        return
    # Use the same lock as the runner. Move only interrupted tasks from this
    # campaign and preserve their evidence for diagnosis.
    with (ROOT / "results/.isaac_replay.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        archive = OUT / "interrupted_isaac"
        archive.mkdir(exist_ok=True)
        for p in partial:
            if not (p / "validation.json").exists():
                p.rename(archive / f"{p.name}_{time.time_ns()}")


def summarize(config):
    runner = sha(ROOT / "scripts/v55_isaac.py")
    gun = dict(**load(GUN), sha=sha(GUN))
    assert read(OUT / "isaac/session/execution.json")["exit_code"] == 0
    sim = read(OUT / "isaac/session/completed.json")
    rows = []
    source = Counter()
    stage_times = defaultdict(list)
    last_replay_at = None
    for row in config["tasks"]:
        task = row["task"]
        folder = task_dir(task)
        x = read(folder / "selection.json")
        initial = read(folder / "core.json")
        timings = planner_stages(folder)
        for k, t in timings.items():
            stage_times[k].append(t)
        record = dict(task=task, accepted=False, source=None, mode=None, failure=x["failure"],
                      initial_core_failure=initial["reason"], qualified_pool_size=initial["candidates"],
                      candidate_augmentation="candidate_augmentation" in timings,
                      fixed_gun_infeasible=(folder / "bound.json").exists() and read(folder / "bound.json")["proven"],
                      analytic_attempts=len(list(folder.glob("analytic_*.json"))),
                      geometry_audits=len(list(folder.glob("*/audit.json"))),
                      process_windows_attempted=sum((folder / mode / "planned.json").exists() for mode in MODES),
                      planning_latency_s=x["selected_at"]-x["started_at"], total_stage_s=sum(timings.values()),
                      search_stage_s=sum(v for k,v in timings.items()
                                         if k not in ("independent_geometry", "independent_bound")),
                      invoked_modules=";".join(timings), **{k+"_s":v for k,v in timings.items()})
        if x["selected"] is not None:
            cmd = x["selected"]
            evidence(cmd)
            h = x["audit"]
            directory = OUT / "isaac" / "tasks" / task
            d = measure(cmd["command"], directory, cmd["command_sha256"], gun, runner)
            assert h["command_sha256"] == cmd["command_sha256"]
            valid = bool(d["isaac_pass"] and h["passed"] and
                         (cmd["mode"]!="strict" or d["strict_pose"]))
            sim_result = directory / "validation.json"
            finished = sim_result.stat().st_mtime
            last_replay_at = max(last_replay_at or finished, finished)
            record.update(d, accepted=valid,
                          source=cmd["source"], mode=cmd["mode"], command_sha256=cmd["command_sha256"],
                          failure=None if valid else "isaac_tcp",
                          replay_seconds=read(sim_result)["seconds"],
                          through_isaac_s=finished-x["started_at"],
                          isaac_queue_and_replay_s=finished-x["selected_at"],
                          **{k: v for k,v in h["metric"].items() if k not in ("passed", "states")},
                          arm_lower_mm=min(min(v["arm_source_lower_mm"], v["arm_lod_lower_mm"])
                                           for v in h["checks"].values()),
                          gun_lower_mm=min(min(v["gun_source_lower_mm"], v["gun_lod_lower_mm"])
                                           for v in h["checks"].values()))
            if record["accepted"]:
                source[cmd["source"]] += 1
        rows.append(record)
    assert sim["tasks"] == sum(r["source"] is not None for r in rows)
    campaign = read(OUT / "campaign.json")
    sealed = OUT / "campaign_end.json"
    if not sealed.exists():
        write(sealed, dict(end_epoch=time.time()))
    end_epoch = read(sealed)["end_epoch"]
    by_source = {k:dict(tasks=v, search_s=quantiles([r["search_stage_s"] for r in rows
                                                     if r["source"]==k and r["accepted"]]),
                        planning_s=quantiles([r["planning_latency_s"] for r in rows
                                              if r["source"]==k and r["accepted"]]))
                 for k,v in source.items()}
    summary = dict(total=len(rows), core=source["core"], strict=sum(r["accepted"] and r["mode"]=="strict" for r in rows),
                   adjusted=sum(r["accepted"] and r["mode"]!="strict" for r in rows),
                   passed=sum(r["accepted"] for r in rows), sources=dict(source),
                   failure_reasons=dict(Counter(r["failure"] or "rejected" for r in rows if not r["accepted"])),
                   command_states=sum(r.get("states", 0) for r in rows if r["accepted"]),
                   independent_isaac_replays=sim["tasks"], execution_wall_s=end_epoch-campaign["start_epoch"],
                   wall_to_final_replay_s=None if last_replay_at is None else last_replay_at-campaign["start_epoch"],
                   planning_latency_s=quantiles([r["planning_latency_s"] for r in rows]),
                   total_stage_s=quantiles([r["total_stage_s"] for r in rows]),
                   search_stage_s=quantiles([r["search_stage_s"] for r in rows]),
                   by_source=by_source,
                   per_stage={k:dict(tasks=len(v), **quantiles(v)) for k,v in stage_times.items()},
                   process_modes=dict(Counter(r["mode"] for r in rows if r["accepted"] and r["mode"]!="strict")),
                   min_arm_mm=min((r["arm_lower_mm"] for r in rows if r["accepted"]),default=None),
                   min_gun_mm=min((r["gun_lower_mm"] for r in rows if r["accepted"]),default=None),
                   max_tcp_mm=max((r["isaac_position_mm"] for r in rows if r["accepted"]),default=None),
                   max_tcp_deg=max((r["isaac_rotation_deg"] for r in rows if r["accepted"]),default=None))
    dest = ROOT / "results/aggregate" / OUT.name
    table(dest / "task_results.csv", rows)
    table(dest / "stage_times.csv", [dict(stage=k, **v) for k, v in summary["per_stage"].items()])
    write(dest / "summary.json", summary)
    mark(None, "batch", "pipeline_summary_saved", tasks=len(rows))
    flush()
    print(summary, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["prepare", "dispatch", "summarize"])
    args = parser.parse_args()
    config = configuration()
    if args.action == "prepare":
        recover_replay()
        if not (OUT / "campaign.json").exists():
            campaign = dict(start_epoch=time.time(), input=rel(OUT / "input.json"))
            if enabled():
                campaign.update(start_epoch=START_NS/1e9, start_epoch_ns=START_NS,
                                start_monotonic_ns=START_MONO_NS)
            write(OUT / "campaign.json", campaign)
        if not (OUT / "replay_queue.json").exists():
            write(OUT / "replay_queue.json", dict(tasks=[], complete=False))
    elif args.action == "dispatch":
        dispatch(config)
    else:
        summarize(config)


if __name__ == "__main__":
    main()
