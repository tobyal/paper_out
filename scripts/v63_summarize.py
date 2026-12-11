"""Aggregate only sealed, measured V6.3 runs and the frozen V6.2 evidence."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
import re

import numpy as np

from v5_common import ROOT, load, read, sha, write
from v62_summarize import intervals, table
from v63_verify import min_margin


PUBLIC = ROOT/"results/aggregate/v63"
OLD = ROOT/"results/aggregate/v62_clean_full"
OLD_PRIVATE = ROOT/"results/v62_clean_full"
NS = 10**9
METHODS = ("B1","B2","B3","Ours")
BUDGETS = (1,2.5,5,10,20,50)
VALIDATION_MODULES = {"audit_tcp","geometry_interval","isaac_kinematic_steps"}
PLANNING_ENVELOPES = {"analytic_branch_search","profile_branch"}


def csv_rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def truth(s):
    return s=="True"


def choose(rows,k,which):
    d=[r[k] for r in rows if r.get(k) is not None]
    return which(d) if d else None


def failure_for(r):
    stat=r["status"]
    message=r.get("message","")
    if stat=="native_collision_saturation":
        return "native_self_capsule_saturation" if "self-colliding configs" in message else "native_environment_saturation"
    if stat=="native_no_path":
        if "Failed to build graph" in message:
            return "native_descartes_graph"
        if "Contact" in message:
            return "native_contact_check"
        if "TrajOpt" in message:
            return "native_trajopt"
    return None if stat=="returned" else stat


def failed_indices(path, label):
    if not path.exists():
        return None
    match=re.search("Failed "+label+r":\n((?:[ \t]+\d+\n)+)",path.read_text(errors="replace"))
    return None if not match else len(match[1].splitlines())


def method_rows(out,method):
    campaign=read(out/"campaign.json")
    t0=campaign["start_monotonic_ns"]
    end=read(out/"campaign_end.json")
    assert end["code_unchanged"]
    clock=lambda t:None if t is None else (t-t0)/NS
    input_data=read(out/"input.json")
    assert len(input_data["tasks"])==162 and sum(r["nodes"] for r in input_data["tasks"])==5796
    native_end=read(out/method/"planning_end.json")
    assert set(native_end["exit_codes"])=={0}
    verify=read(out/"verification_end.json") if (out/"verification_end.json").exists() else None
    traces=sorted((out/"timing").glob("*.jsonl"))
    all_events=[json.loads(line) for p in traces for line in p.read_text().splitlines()]
    events=[d for d in all_events if d["stage"] in (method,"batch")]
    replay={e["task"].split("__")[-1]:e for e in events if e["module"]=="isaac_completed"}
    rows=[]
    for data in input_data["tasks"]:
        task=data["task"]
        folder=out/method/"tasks"/task
        r=read(folder/"result.json")
        assert r["nodes"]==data["nodes"] and r["target_sha256"]==data["target_sha256"] and r["method"]==method
        vfile=folder/"verification.json"
        audit=read(vfile) if vfile.exists() else {}
        sim=read(folder/"simulation.json") if (folder/"simulation.json").exists() else {}
        if r["status"]=="returned":
            assert verify and audit["native_path_sha256"]==r["path_sha256"]
        if audit.get("passed"):
            assert sim and task in replay and sim["strict_pose"]==sim["isaac_pass"]
        if r["status"]=="timeout" and (folder/"native_start.json").exists():
            # The supervisor killed the child before its Python journal could
            # flush. Preserve the two measured timestamps and their provenance.
            begin=read(folder/"native_start.json")
            events.append(dict(task=task,stage=method,module="native_planning",
                role="supervisor_observed",pid=begin["pid"],status="timeout",
                start_rel_ns=r["started_mono_ns"]-t0,end_rel_ns=r["ended_mono_ns"]-t0,
                start_epoch_ns=r["started_epoch_ns"],end_epoch_ns=r["ended_epoch_ns"],
                elapsed_ns=r["ended_mono_ns"]-r["started_mono_ns"]))
        accepted=bool(sim.get("isaac_pass") and audit.get("passed"))
        checks=audit.get("checks",{}).values()
        nodes=audit.get("nodes",{})
        reasons=list(audit.get("failures",[]))
        if sim and not sim["isaac_pass"]:
            reasons.append("isaac_tcp")
        verify_reason=";".join(reasons) or None
        stages=r.get("native_tasks",[])
        rows.append(dict(method=method,task=task,robot=data["robot"],reference_nodes=data["nodes"],
                         target_sha256=data["target_sha256"],native_status=r["status"],native_declared=r.get("native_valid"),
                         baseline_failure=failure_for(r),native_message=" ".join(r.get("message","").split()) or None,
                         native_count=r.get("returned_nodes",data["nodes"] if r["status"]=="returned" else None),
                         native_descartes_ok=any("DescartesMotionPlannerTask"==e["name"] and e["status"]==1 for e in stages),
                         native_trajopt_seen=any("TrajOptMotionPlannerTask" in e["name"] for e in stages),
                         native_trajopt_ok=any("TrajOptMotionPlannerTask" in e["name"] and e["status"]==1 for e in stages),
                         native_failed_vertices=failed_indices(folder/"native.log","vertices"),
                         native_failed_edges=failed_indices(folder/"native.log","edges"),
                         start_s=clock(r.get("started_mono_ns")),native_end_s=clock(r.get("ended_mono_ns")),
                         planning_active_s=r.get("planner_seconds"),
                         audit_ended_s=clock(audit.get("complete_mono_ns")),
                         replay_ended_s=replay[task]["end_rel_ns"]/NS if task in replay else None,
                         acceptance_failure=verify_reason if audit else ("no_native_output" if r["status"]!="returned" else None),
                         geometry_checked=bool(nodes),geometry_node_pass=nodes.get("passed"),
                         geometry_interval_pass=len(checks)==2 and all(c["passed"] for c in checks),
                         geometry_passed=bool(audit.get("passed")),simulated=bool(sim),accepted=accepted,
                         strict=accepted,fixed180=accepted,adjusted=False,distance_max_delta_mm=0. if accepted else None,
                         work_distance_mm=180,phase="strict_nominal",
                         coarse_position_mm=audit.get("coarse_position_mm"),coarse_rotation_deg=audit.get("coarse_rotation_deg"),
                         dense_position_mm=audit.get("dense_pose",{}).get("position_mm"),
                         dense_rotation_deg=audit.get("dense_pose",{}).get("rotation_deg"),
                         rail_step_mm=audit.get("rail_step_mm"),joint_step_deg=audit.get("joint_step_deg"),
                         coarse_continuity_pass=audit.get("coarse_continuity_pass"),
                         node_arm_margin_mm=min(nodes["arm_source_mm"],nodes["arm_lod_mm"]) if nodes else None,
                         node_gun_margin_mm=min(nodes["gun_source_mm"],nodes["gun_lod_mm"]) if nodes else None,
                         node_arm_self_mm=nodes.get("arm_self_mm"),node_gun_self_mm=nodes.get("gun_self_mm"),
                         node_arm_source_mm=nodes.get("arm_source_mm"),node_arm_lod_mm=nodes.get("arm_lod_mm"),
                         node_gun_source_mm=nodes.get("gun_source_mm"),node_gun_lod_mm=nodes.get("gun_lod_mm"),
                         interval_clearance_pass=all(c["arm_pass"] and c["gun_source_lower_mm"]>20.
                                                     and c["gun_lod_lower_mm"]>20. for c in checks) if checks else None,
                         containment_pass=all(c["containment_pass"] for c in checks) if checks else None,
                         arm_lower_mm=min((min_margin(c,"arm") for c in checks),default=None),
                         gun_lower_mm=min((min_margin(c,"gun") for c in checks),default=None),
                         isaac_position_mm=sim.get("isaac_position_mm"),isaac_rotation_deg=sim.get("isaac_rotation_deg"),
                         states=sim.get("states"),measurement_sha256=sim.get("measurement_sha256"),
                         native_result_sha256=sha(folder/"result.json")))
    hardware=dict(cpu_count=campaign["cpu_count"],gpu=campaign["gpu"],os=campaign["os"],
                  start_epoch_ns=campaign["start_epoch_ns"],workers=native_end["workers"],
                  settings_sha256=hashlib.sha256(json.dumps(input_data["settings"],sort_keys=True).encode()).hexdigest(),
                  campaign_sha256=sha(out/"campaign.json"),approved_inputs=len(campaign["nominal_input_hashes"]),
                  campaign_end_sha256=sha(out/"campaign_end.json"),reference_manifest_sha256=sha(out/"input.json"),
                  weight_sha256=input_data["weights_sha256"],arm_sha256=input_data["robot_sha256"],
                  gun_sha256=input_data["gun_sha256"],source_hashes={k:v for k,v in campaign["code_sha256"].items()
                      if "v63_" in k})
    plan_events=[dict(start_rel_ns=round(r["start_s"]*NS),end_rel_ns=round(r["native_end_s"]*NS))
                 for r in rows if r["start_s"] is not None and r["native_end_s"] is not None]
    stats=dict(run=out.relative_to(ROOT).as_posix(),hardware=hardware,
               planning_workers_done_s=clock(native_end["monotonic_ns"]),
               exit_s=clock(end["monotonic_ns"]),native_time=intervals(plan_events))
    return rows,events,stats,input_data


def is_ours_planning(event):
    compute=event["role"]=="compute" and event["module"] not in VALIDATION_MODULES
    return bool(event["task"] and (compute or event["module"] in PLANNING_ENVELOPES))


def ours_rows(official_input):
    task_data={r["task"]:r for r in official_input["tasks"]}
    stats=read(OLD/"timing_summary.json")
    summary=read(OLD/"summary.json")
    timing={r["task"]:r for r in csv_rows(OLD/"timing_tasks.csv")}
    activity=defaultdict(list)
    traces=csv_rows(OLD/"timing_spans.csv")
    timeline=[]
    for e in traces:
        for k in ("start_rel_ns","end_rel_ns","elapsed_ns","start_epoch_ns","end_epoch_ns","pid"):
            e[k]=int(e[k])
        timeline.append(e)
        if is_ours_planning(e):
            activity[e["task"]].append(e)
    rows=[]
    for r in csv_rows(OLD/"task_results.csv"):
        task=r["task"]
        data=task_data[task]
        t=timing[task]
        selected=read(OLD_PRIVATE/"tasks"/task/"selection.json")["selected"]
        assert selected["command_sha256"]==r["command_sha256"]
        command=ROOT/selected["command"]
        assert sha(command)==r["command_sha256"]
        cmd=load(command)
        assert str(cmd["source_target_sha256"])==data["target_sha256"]
        assert np.allclose(cmd["T_F_TCP"],official_input["tools"][data["tool"]],rtol=0.,atol=1e-12)
        q=cmd["q"][cmd["node_indices"]]
        assert len(q)==data["nodes"]
        delta=abs(np.diff(q,axis=0)).max(axis=0)
        tags=dict(stage=t["stage"],core_failure=r["initial_core_failure"],mode=r["mode"],source=r["source"])
        emitted_ns=round(float(t["plan_submitted_s"])*NS)
        spent=[dict(start_rel_ns=e["start_rel_ns"],end_rel_ns=min(e["end_rel_ns"],emitted_ns))
               for e in activity[task] if e["start_rel_ns"]<emitted_ns]
        rows.append(dict(method="Ours",task=task,robot=data["robot"],reference_nodes=data["nodes"],
                         target_sha256=data["target_sha256"],native_status="frozen_accepted",
                         native_declared=True,baseline_failure=None,geometry_checked=True,
                         geometry_node_pass=True,geometry_interval_pass=True,geometry_passed=True,
                         simulated=True,accepted=truth(r["accepted"]),strict=r["mode"]=="strict",
                         fixed180=r["mode"] in ("strict","catalog180","fixed180"),adjusted=r["mode"]!="strict",
                         distance_max_delta_mm=max(abs(float(r[k])-180.) for k in
                                                   ("min_work_distance_mm","max_work_distance_mm")),
                         work_distance_mm=180,phase=t["stage"],**tags,
                         start_s=float(t["first_planning_start_s"]),native_end_s=float(t["plan_submitted_s"]),
                         audit_ended_s=float(t["geometry_passed_s"]),replay_ended_s=float(t["replay_finished_s"]),
                         planning_active_s=intervals(spent)["active_union_s"],
                         rail_step_mm=float(delta[0]*1000),joint_step_deg=float(np.rad2deg(delta[1:]).max()),
                         coarse_continuity_pass=True,arm_lower_mm=float(r["arm_lower_mm"]),
                         gun_lower_mm=float(r["gun_lower_mm"]),isaac_position_mm=float(r["isaac_position_mm"]),
                         isaac_rotation_deg=float(r["isaac_rotation_deg"]),states=int(r["states"]),
                         measurement_sha256=r["measurement_sha256"]))
    assert len(rows)==summary["passed"]==162
    return rows,timeline,dict(run=OLD.relative_to(ROOT).as_posix(),planning_workers_done_s=None,
                              exit_s=stats["child_returned_wall_s"],
                              hardware=dict(frozen_timing_sha256=sha(OLD/"timing_spans.csv"),
                                            frozen_task_result_sha256=sha(OLD/"task_results.csv"),
                                            start_epoch_ns=stats["start_epoch_ns"]))


def comparison(method,rows,run,difficult):
    ok=[r for r in rows if r["accepted"]]
    emitted=[r for r in rows if r["native_status"] in ("returned","frozen_accepted")]
    cases=[r for r in rows if r["task"] in difficult]
    result=dict(method=method,total=len(rows),native_declared=sum(bool(r["native_declared"]) for r in rows),
                native_usable=len(emitted),strict=sum(r["strict"] for r in rows),
                fixed180=sum(r["fixed180"] for r in rows),full=len(ok),adjusted=sum(r["adjusted"] for r in rows),
                native_descartes_ok=sum(bool(r.get("native_descartes_ok")) for r in rows) if method in ("B2","B3") else None,
                native_trajopt_seen=sum(bool(r.get("native_trajopt_seen")) for r in rows) if method=="B3" else None,
                native_trajopt_ok=sum(bool(r.get("native_trajopt_ok")) for r in rows) if method=="B3" else None,
                geometry_checked=sum(r["geometry_checked"] for r in rows),
                node_geometry_pass=sum(bool(r["geometry_node_pass"]) for r in rows),
                interval_geometry_pass=sum(bool(r["geometry_interval_pass"]) for r in rows),
                geometry_passed=sum(r["geometry_passed"] for r in rows),simulated=sum(r["simulated"] for r in rows),
                states=sum(r["states"] or 0 for r in rows),hard_full=sum(r["accepted"] for r in cases),
                hard_native_usable=sum(r in emitted for r in cases),
                last_attempt_s=choose(rows,"native_end_s",max),last_command_s=choose(emitted,"native_end_s",max),
                last_audit_decision_s=choose(rows,"audit_ended_s",max),
                last_geometry_s=choose([r for r in rows if r["geometry_passed"]],"audit_ended_s",max),
                last_replay_s=choose([r for r in rows if r["simulated"]],"replay_ended_s",max),
                planning_workers_done_s=run["planning_workers_done_s"],exit_s=run["exit_s"])
    for k in ("distance_max_delta_mm","isaac_position_mm","isaac_rotation_deg","rail_step_mm","joint_step_deg"):
        result[k]=choose(ok,k,max)
    for k in ("arm_lower_mm","gun_lower_mm"):
        result[k]=choose(ok,k,min)
    return result


def aggregate(outputs):
    PUBLIC.mkdir(parents=True,exist_ok=True)
    rows, runs, events = {}, {}, {}
    inputs=None
    for method,out in zip(METHODS[:3],outputs):
        rows[method],events[method],runs[method],source=method_rows(out,method)
        if inputs is not None:
            for k in ("tasks","tools","weights_sha256","robot_sha256","gun_sha256","vehicle_lod_hashes"):
                # Per-run converted filenames differ. Compare all source inputs.
                if k=="tasks":
                    fields=("task","target","target_sha256","nodes","robot","tool")
                    assert [[r[f] for f in fields] for r in source[k]]==[[r[f] for f in fields] for r in inputs[k]]
                else:
                    assert source[k]==inputs[k],k
        inputs=source
    rows["Ours"],events["Ours"],runs["Ours"]=ours_rows(inputs)
    hard={r["task"]:(r["phase"],r["core_failure"]) for r in rows["Ours"] if r["phase"]!="1.3"}
    assert len(hard)==15
    values=[comparison(m,rows[m],runs[m],hard) for m in METHODS]
    for r in values:
        method=r["method"]
        planning=(is_ours_planning if method=="Ours" else lambda e:e["module"]=="native_planning")
        for k,include in (
            ("compute_union_s",planning),
            ("audit_union_s",lambda e:e["module"]=="independent_geometry"),
            ("replay_union_s",lambda e:e["module"]=="isaac_replay"),
            ("isaac_lock_wait_s",lambda e:e["module"]=="isaac_lock"),
        ):
            r[k]=intervals([e for e in events[method] if include(e)]).get("active_union_s")
    all_rows=[r for m in METHODS for r in rows[m]]
    assert len(all_rows)==648 and sum(r["accepted"] for r in rows["Ours"])==162
    table(PUBLIC/"comparison.csv",values)
    table(PUBLIC/"task_results.csv",all_rows)
    table(PUBLIC/"difficult_paths.csv",[
        dict(ours_phase=hard[r["task"]][0],ours_core_failure=hard[r["task"]][1],**r)
        for r in all_rows if r["task"] in hard])
    table(PUBLIC/"budget_counts.csv",[
        dict(method=m,budget_s=b,accepted=sum(r["accepted"] and r["planning_active_s"] is not None
             and r["planning_active_s"]<=b for r in rows[m]),
             native_returned=sum(r["native_status"] in ("returned","frozen_accepted") and
                   r["planning_active_s"] is not None and r["planning_active_s"]<=b for r in rows[m]))
        for m in METHODS for b in BUDGETS])
    progress, modules, reasons, timing = [], [], [], []
    for method in METHODS:
        by_module=defaultdict(list)
        for e in events[method]:
            timing.append(dict(method=method,**{k:(json.dumps(v,separators=(",",":")) if isinstance(v,dict) else v)
                                                for k,v in e.items()}))
            by_module[e["module"], e["role"]].append(e)
        for (module,role), items in sorted(by_module.items()):
            stat=intervals(items)
            if stat:
                modules.append(dict(method=method,module=module,role=role,events=len(items),**stat))
        for label,field,criterion in [
            ("candidate","native_end_s",lambda r:r["native_status"] in ("returned","frozen_accepted")),
            ("geometry","audit_ended_s",lambda r:r["geometry_passed"]),
            ("replay","replay_ended_s",lambda r:r["accepted"])]:
            series=sorted((r[field],r["task"]) for r in rows[method] if criterion(r))
            progress.extend(dict(method=method,milestone=label,seconds=t,task=task,paths=i)
                            for i,(t,task) in enumerate(series,1))
        for c in ("baseline_failure","acceptance_failure"):
            counts=Counter(reason for r in rows[method] for reason in (r.get(c) or "").split(";") if reason)
            reasons.extend(dict(method=method,stage=c,reason=k,count=v) for k,v in counts.most_common())
    table(PUBLIC/"timing_modules.csv",modules)
    table(PUBLIC/"timing_spans.csv",timing)
    table(PUBLIC/"timing_progress.csv",progress)
    table(PUBLIC/"failure_reasons.csv",reasons)
    diag=outputs[0]/"capsule_diagnostics.json"
    if diag.exists():
        links=["rail_base","robot_base",*(f"link_{i}" for i in range(1,7)),"flange"]
        table(PUBLIC/"cppflow_capsule_diagnostics.csv",[
            dict(task=d["task"],sampled=d["candidates"],any_self_hit=d["colliding"],
                 link_a=links[p["link_index_a"]],link_b=links[p["link_index_b"]],pair_hits=p["count"])
            for d in read(diag) for p in d["pairs"]])
    write(PUBLIC/"summary.json",dict(methods=values,cohort=162,reference_nodes=5796,
                                    run_provenance=runs,difficult_tasks=hard))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--b1",type=Path,default=ROOT/"results/v63_b1")
    parser.add_argument("--b2",type=Path,default=ROOT/"results/v63_b2")
    parser.add_argument("--b3",type=Path,default=ROOT/"results/v63_b3")
    args=parser.parse_args()
    aggregate([x.resolve() for x in (args.b1,args.b2,args.b3)])
