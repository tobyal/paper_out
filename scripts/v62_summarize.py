"""Summarize persisted V6.2 intervals on one clock, preserving concurrency."""
import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path

import numpy as np

from v62_timing import stage_for


NS = 10**9
PHASES = ("1.1", "1.2", "1.3", "2", "3", "4")
CHECKPOINTS = ("plan", "geometry", "replay")
AUDIT = ("independent_geometry", "audit_tcp", "geometry_interval")
REPLAY = ("isaac_replay", "isaac_kinematic_steps")


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def table(path, rows):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def intervals(events):
    """Measure occupied wall time as the union of half-open intervals."""
    spans = sorted((e["start_rel_ns"], e["end_rel_ns"]) for e in events
                   if e["start_rel_ns"] < e["end_rel_ns"])
    if not spans:
        return {}
    first, last = spans[0]
    left = first
    covered = 0
    for start, end in spans[1:]:
        if start > last:
            covered += last - left
            left = start
        last = max(last, end)
    covered += last - left
    changes = sorted([(start, 1) for start, _ in spans]+[(end, -1) for _, end in spans])
    live = maximum = 0
    for _, delta in changes:
        live += delta
        maximum = max(live, maximum)
    return dict(first_start_s=first/NS, last_end_s=last/NS, span_s=(last-first)/NS,
                active_union_s=covered/NS, max_overlap=maximum)


def event_rows(out, campaign, exit_info):
    events = []
    stop = exit_info["returned_mono_ns"]-campaign["start_monotonic_ns"]
    files = sorted((out / "timing").glob("*.jsonl"))
    if not files:
        raise ValueError("The campaign has no timing journals")
    for path in files:
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                e = json.loads(line)
                if (e["pid"] != int(path.stem) or
                        not 0 <= e["start_rel_ns"] <= e["end_rel_ns"] <= stop or
                        e["elapsed_ns"] != e["end_rel_ns"]-e["start_rel_ns"]):
                    raise ValueError(f"Invalid time in {path}: {e}")
                if "queue_ns" in e:
                    assert 0 <= e["queued_rel_ns"] <= e["start_rel_ns"]
                    assert e["queue_ns"] == e["start_rel_ns"]-e["queued_rel_ns"]
                events.append(e)
    return sorted(events, key=lambda e: (e["start_rel_ns"], e["end_rel_ns"], e["pid"]))


def modules(events):
    grouped = defaultdict(list)
    for e in events:
        if e["role"] != "marker":
            grouped[e["stage"], e["module"], e["role"]].append(e)
    rows = []
    for (stage, module, role), group in sorted(grouped.items()):
        waits = [dict(start_rel_ns=e["queued_rel_ns"], end_rel_ns=e["start_rel_ns"])
                 for e in group if "queue_ns" in e]
        wait = intervals(waits)
        row = dict(stage=stage, module=module, role=role, calls=len(group),
                   tasks=len({e["task"] for e in group if e["task"] is not None}),
                   reported_passes=sum(e["status"]=="passed" for e in group),
                   rejections=sum(e["status"]=="rejected" for e in group),
                   **intervals(group))
        if waits:
            row.update(queue_calls=len(waits), queue_active_union_s=wait.get("active_union_s",0.0),
                       max_single_queue_s=max(e["queue_ns"] for e in group if "queue_ns" in e)/NS)
        for field in ("groups", "candidates", "valid_candidates", "paths", "states"):
            for direction in ("inputs", "outputs"):
                found=[e[direction][field] for e in group if field in e[direction]]
                if found:
                    row[f"{direction}_{field}"]=sum(found)
        rows.append(row)
    return rows


def flatten(e):
    row = {k:v for k,v in e.items() if k not in ("inputs","outputs")}
    for k in ("start_rel_ns","end_rel_ns","elapsed_ns","queue_ns"):
        if k in e:
            row[k.removesuffix("_ns")+"_s"]=e[k]/NS
    for k in ("inputs","outputs"):
        row[k]=json.dumps(e[k], ensure_ascii=False, sort_keys=True)
    return row


def summarize(out):
    out = out.resolve()
    dest = out.parent/"aggregate"/out.name
    campaign, cold = read(out/"campaign.json"), read(out/"cold_end.json")
    assert cold["exit_code"] == 0 and cold["code_unchanged"]
    assert cold["started_epoch_ns"] == campaign["start_epoch_ns"]
    assert cold["started_mono_ns"] == campaign["start_monotonic_ns"]
    assert read(out/"isaac/session/execution.json")["exit_code"] == 0
    events = event_rows(out, campaign, cold)
    assert not any(e["status"]=="error" for e in events)
    lookup = defaultdict(list)
    for e in events:
        lookup[e["task"],e["module"]].append(e)

    def one(task, module, key=None):
        found = lookup[task,module]
        if key is not None:
            found = [e for e in found if e["inputs"].get("key",e["outputs"].get("key"))==key]
        if len(found)!=1:
            raise ValueError(f"Expected one {task} {module} {key}, received {len(found)}")
        return found[0]

    with (dest/"task_results.csv").open(encoding="utf-8",newline="") as f:
        base = {r["task"]:r for r in csv.DictReader(f)}
    task_ids = {r["task"] for r in read(out/"input.json")["tasks"]}
    assert set(base)==task_ids and len(task_ids)==162
    readiness=read(out/"replay_queue.json")
    assert readiness["complete"]
    queue={r["task"]:r for r in readiness["tasks"]}
    task_rows=[]
    stages=Counter()
    points=[]
    milestone_rows=[]
    for task in sorted(task_ids):
        folder=out/"tasks"/task
        core=read(folder/"core.json")
        selection=read(folder/"selection.json")
        cmd=selection["selected"]
        summary=base[task]
        initial=one(task,"ikflow")
        start=one(task,"planning_started")
        one(task,"core_completed")
        refines=lookup[task,"bounded_tcp_lm"]
        filters=lookup[task,"geometry_qualification"]
        assert len(refines)==(2 if core["candidates"]==175 else 1)
        assert len(filters)==len(core["qualifications"])
        with np.load(folder/"pool.npz",allow_pickle=False) as pool:
            q=pool["q"]
            assert q.shape[0]==core["candidates"] and q.shape[-1]==7
            assert initial["outputs"]["groups"]==175
            assert initial["outputs"]["candidates"]==175*q.shape[1]
            assert sum(e["outputs"]["candidates"] for e in refines)==q.shape[0]*q.shape[1]
            assert sum(e["outputs"]["valid_candidates"] for e in refines)==int(pool["pose_eligible"].sum())
            assert sum(e["outputs"]["valid_candidates"] for e in filters)==int(pool["eligible"].sum())
        row=dict(task=task,first_planning_start_s=start["start_rel_ns"]/NS,
                 initial_failure=core["reason"],final_failure=summary["failure"],
                 candidate_groups=initial["outputs"]["groups"],generated_candidates=initial["outputs"]["candidates"],
                 refined_candidates=sum(e["outputs"]["candidates"] for e in refines),
                 eligible_tcp_candidates=sum(e["outputs"]["valid_candidates"] for e in refines),
                 eligible_geometry_candidates=sum(e["outputs"]["valid_candidates"] for e in filters),
                 selected=cmd is not None, replay_passed=summary["accepted"]=="True")
        if cmd is not None:
            key=cmd["key"]
            phase=stage_for(cmd["source"],cmd["mode"])
            audit=selection["audit"]
            sim=read(out/"isaac/tasks"/task/"validation.json")
            plan=one(task,"command_submitted",key)
            dispatch=one(task,"audit_dispatched",key)
            verifier=one(task,"independent_geometry",key)
            geometric=one(task,"audit_completed",key)
            selected=one(task,"path_selected",key)
            enqueue=one(task,"isaac_enqueued",key)
            sim_span=one(task,"isaac_replay",key)
            replay=one(task,"isaac_completed",key)
            identity=cmd["command_sha256"]
            assert identity==queue[task]["reference_sha256"]==audit["command_sha256"]==sim["reference_sha256"]
            assert identity==plan["outputs"]["sha256"]==geometric["outputs"]["sha256"]==replay["outputs"]["sha256"]
            assert audit["passed"] and geometric["status"]=="passed"
            assert {e["inputs"]["level"] for e in lookup[task,"geometry_interval"]
                    if e["inputs"]["key"]==key and e["status"]=="passed"}=={"coarse","dense"}
            assert (sim["status"]=="PASSED")==row["replay_passed"]==(replay["status"]=="passed")
            assert replay["outputs"]["states"]==int(summary["states"])
            assert dispatch["outputs"]["submitted_mono_ns"]==campaign["start_monotonic_ns"]+plan["end_rel_ns"]
            assert enqueue["outputs"]["selected_mono_ns"]==campaign["start_monotonic_ns"]+selected["end_rel_ns"]
            assert sim_span["queued_rel_ns"]==enqueue["start_rel_ns"] and verifier["queued_rel_ns"]==dispatch["start_rel_ns"]
            assert plan["end_rel_ns"]<=dispatch["start_rel_ns"]<=verifier["start_rel_ns"]<=geometric["end_rel_ns"]
            assert geometric["end_rel_ns"]<=selected["end_rel_ns"]<=enqueue["end_rel_ns"]<=sim_span["start_rel_ns"]<=replay["end_rel_ns"]
            row.update(stage=phase,source=cmd["source"],mode=cmd["mode"],command_sha256=identity,
                       plan_submitted_s=plan["end_rel_ns"]/NS,
                       geometry_passed_s=geometric["end_rel_ns"]/NS,
                       selected_s=selected["end_rel_ns"]/NS,
                       replay_finished_s=replay["end_rel_ns"]/NS,
                       request_to_audit_dispatch_s=(dispatch["start_rel_ns"]-plan["end_rel_ns"])/NS,
                       audit_pool_queue_s=verifier["queue_ns"]/NS,audit_elapsed_s=verifier["elapsed_ns"]/NS,
                       audit_to_selection_s=(selected["end_rel_ns"]-geometric["end_rel_ns"])/NS,
                       selection_to_replay_dispatch_s=(enqueue["end_rel_ns"]-selected["end_rel_ns"])/NS,
                       replay_queue_s=sim_span["queue_ns"]/NS,replay_elapsed_s=sim_span["elapsed_ns"]/NS)
            evidence={"plan":plan,"geometry":geometric}
            if row["replay_passed"]:
                stages[phase]+=1
                evidence["replay"]=replay
            for k,e in evidence.items():
                points.append((e["end_rel_ns"],k,phase,task))
        task_rows.append(row)
    assert len(queue)==sum(r["selected"] for r in task_rows)
    assert sum(stages.values())==read(dest/"summary.json")["passed"]
    for (task,module), names in lookup.items():
        if module=="process_node_batch":
            for e in names:
                mode=e["inputs"]["mode"]
                assert sum(a["inputs"]["mode"]==mode for a in lookup[task,"process_node_search"])==e["inputs"]["nodes"]
        if module=="process_seed_pipeline":
            for e in names:
                mode, profile=e["inputs"]["mode"],e["inputs"]["profile"]
                key=f"{mode}_{profile}"
                for child in ("process_seed_ikflow","process_seed_tcp_lm",
                              "process_seed_pose_qualification","process_seed_geometry_qualification"):
                    [span]=[a for a in lookup[task,child] if a["inputs"]["profile"]==key]
                    assert e["start_rel_ns"]<=span["start_rel_ns"]<=span["end_rel_ns"]<=e["end_rel_ns"]

    for phase in PHASES:
        planning=[e for e in events if e["stage"]==phase and e["role"] in ("compute","envelope")
                  and e["module"] not in (*AUDIT,*REPLAY)]
        part=dict(stage=phase, paths_recovered=stages[phase],
                  planning_tasks=len({e["task"] for e in planning}),
                  **{"planning_"+k:v for k,v in intervals(planning).items()})
        part.update({f"last_{k}_s":max((t for t,kind,p,task in points if kind==k and phase==p),default=None)
                     for k in CHECKPOINTS})
        for k in CHECKPOINTS:
            value=part[f"last_{k}_s"]
            part[f"last_{k}_s"]=value/NS if value is not None else None
        milestone_rows.append(part)
    progress=[]
    counters=Counter()
    cohort_counts=Counter()
    for t,k,p,task in sorted(points):
        counters[k]+=1
        cohort_counts[k,p]+=1
        progress.append(dict(time_s=t/NS,task=task,event=k,stage=p,cohort_count=cohort_counts[k,p],
                             submitted=counters["plan"],geometrically_accepted=counters["geometry"],
                             replay_passed=counters["replay"]))
    summary=dict(start_epoch_ns=campaign["start_epoch_ns"], paths_total=len(task_ids),paths_by_phase=dict(stages),
                 passed=read(dest/"summary.json")["passed"], trace_events=len(events),
                 proposed_commands=sum(e["module"]=="command_submitted" for e in events),
                 child_returned_wall_s=(cold["returned_mono_ns"]-cold["started_mono_ns"])/NS,
                 child_returned_epoch_ns=cold["returned_epoch_ns"], exit_code=cold["exit_code"],
                 phase_timing=milestone_rows, checkpoints={})
    for k in CHECKPOINTS:
        times=[(t,task) for t,kind,p,task in points if kind==k]
        summary["checkpoints"][k]=dict(paths=len(times),last_s=max(times)[0]/NS if times else None,
                                        final_task=max(times)[1] if times else None)
    summary["pipeline_summary_s"]=one(None,"pipeline_summary_saved")["end_rel_ns"]/NS
    summary["isaac_session_done_s"]=one(None,"isaac_session_completed")["end_rel_ns"]/NS
    for name,records in (("timing_spans.csv", [flatten(e) for e in events]),
                         ("timing_modules.csv", modules(events)),("timing_stage_summary.csv", milestone_rows),
                         ("timing_tasks.csv",task_rows),("timing_progress.csv",progress)):
        table(dest/name, records)
    (dest/"timing_summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
    return summary


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    print(json.dumps(summarize(a.output),indent=2),flush=True)


if __name__=="__main__":
    main()
