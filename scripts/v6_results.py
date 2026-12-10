"""Rebuild public scalar evidence and the frozen paper figure/table inputs."""
import argparse
from collections import Counter
from statistics import median

from v5_common import ROOT,read,sha,write
from v6_common import BUDGETS,OUT,PUBLIC,V54,V55,specification,table,task_population

METHODS=("flange","tcp","bounded_tcp")
E1=("numeric","flow")
G=("G0","G1","G2","G3")


def med(values):
    x=[a for a in values if a is not None]
    return median(x) if x else None


def subset(d,keys):
    return {k:d.get(k) for k in keys}


def available(stage):
    return {f.parent.name:read(f) for f in (OUT/stage).glob("*/result.json")}


def count(rows,key):
    return sum(bool(r.get(key)) for r in rows)


def group(rows,key):
    return {k:[r for r in rows if r[key]==k] for k in sorted(set(r[key] for r in rows))}


def budget_number(path,t):
    return path is not None and path<=t


def e1(tasks):
    rows=[];paired=[];first={}
    for t in tasks:
        pair={}
        for mode in E1:
            f=OUT/"e1"/t/mode/"result.json"
            post=OUT/"e1_geometry"/t/mode/"result.json"
            if not f.exists():
                continue
            r=read(f);d=r["detail"]
            h=read(post) if post.exists() else {}
            if h:
                assert h["source_sha256"]==sha(f)
            m=r.get("metrics") or {}
            rounds=r["rounds"]
            sample=sum(x["sample_seconds"] for x in rounds) if rounds else d.get("candidate_seconds")
            candidates=sum(x["candidate_batch"] for x in rounds) if rounds else d.get("initialization_count")
            n=dict(task=t,method=mode,nodes=r["nodes"],first_valid_s=r["first_valid_s"],elapsed_s=r["elapsed_s"],
                   kinematic_success=r["kinematic_success"],candidates=candidates,candidate_sample_s=sample,
                   candidate_stage_median_s=med(x["sample_seconds"] for x in rounds),
                   numeric_completed_nodes=d.get("completed_waypoints"),numeric_surviving_full_chains=d.get("surviving_chains"),
                   candidate_slots_per_sample_s=candidates/sample if candidates and sample else None,
                   dp_seconds=sum(x["dp_seconds"] for x in rounds) if rounds else None,
                   **subset(m,("position_mm","orientation_deg","joint_deg","rail_mm")),geometry_postcheck_present=bool(h),
                   first_path_node_20mm=h.get("nodes",{}).get("passed"),
                   first_path_intervals_20mm=h.get("first_candidate_has_full_intervals"),
                   first_path_plus_geometry_s=h.get("first_candidate_plus_geometry_s"))
            rows.append(n);pair[mode]=n
        if len(pair)==2 and all(pair[k]["first_valid_s"] is not None for k in E1):
            a,b=(pair[k]["first_valid_s"] for k in E1)
            paired.append(dict(task=t,numeric_s=a,flow_s=b,numeric_minus_flow_s=a-b,numeric_over_flow=a/b,
                               numeric_joint_deg=pair["numeric"]["joint_deg"],flow_joint_deg=pair["flow"]["joint_deg"],
                               numeric_rail_mm=pair["numeric"]["rail_mm"],flow_rail_mm=pair["flow"]["rail_mm"]))
        if len(pair)==2:
            first[t]={k:v["first_valid_s"] for k,v in pair.items()}
    bins=[]
    for mode,rs in group(rows,"method").items():
        for b in BUDGETS:
            n=count([r for r in rs if budget_number(r["first_valid_s"],b)],"kinematic_success")
            geo=sum(budget_number(r["first_path_plus_geometry_s"],b) for r in rs)
            bins.append(dict(method=mode,budget_s=b,kinematic_pass=n,total=len(rs),kinematic_rate=n/len(rs),
                             first_path_plus_geometry_pass=geo,
                             postcheck_available=count(rs,"geometry_postcheck_present"),
                             first_path_node_20mm=count(rs,"first_path_node_20mm"),
                             first_path_intervals_20mm=count(rs,"first_path_intervals_20mm")))
    win={str(b):dict(
        flow_only=sum(budget_number(r["flow"],b) and not budget_number(r["numeric"],b) for r in first.values()),
        numeric_only=sum(budget_number(r["numeric"],b) and not budget_number(r["flow"],b) for r in first.values()))
         for b in BUDGETS}
    summary=dict(paired=len(paired),paired_numeric_median_s=med(r["numeric_s"] for r in paired),
                 paired_flow_median_s=med(r["flow_s"] for r in paired),
                 paired_median_ratio=med(r["numeric_over_flow"] for r in paired),
                 flow_faster=sum(r["flow_s"]<r["numeric_s"] for r in paired),discordance_by_budget=win,budgets=bins)
    return rows,paired,bins,summary


def e2(tasks):
    rows=[];traces=[];by_budget=[];scenarios={};paired=[]
    for t in tasks:
        f=OUT/"e2"/t/"result.json"
        if not f.exists():
            continue
        common=read(f)
        per={}
        for m in METHODS:
            r=read(f.parent/m/"result.json")
            assert r["shared_sha256"]==common["shared_sha256"] and not r["projection"]
            other=r["by_budget"]["50.0"] or {}
            metric=("position_mm","orientation_deg","joint_deg","rail_mm")
            n=dict(task=t,method=m,nodes=common["nodes"],shared_sha256=r["shared_sha256"],
                   first_valid_s=r["first_valid_s"],elapsed_s=r["elapsed_s"],initial_valid=r["trace"][0]["success"],
                   pose_candidates_total=r["total_candidate_nodes"],raw_pose_eligible=common["initial_pose_nodes"],
                   pose_eligible=r["eligible_nodes"],covered_layers=r["eligible_layers"],converted=r["converted"],
                   lost=r["lost"],pose_refinement_s=r["pool_seconds"],**subset(other,metric))
            rows.append(n)
            per[m]=n
            for index,k in enumerate(r["trace"]):
                traces.append(dict(task=t,method=m,iteration=index,stage=k["stage"],seconds=k["seconds"],
                                   accepted=k["success"],**subset(k,metric)))
            for b in BUDGETS:
                q=r["by_budget"][str(b)] or {}
                by_budget.append(dict(task=t,method=m,budget_s=b,passed=budget_number(r["first_valid_s"],b),
                                      **subset(q,metric)))
        scenarios[t]=per
        if all(n["first_valid_s"] is not None for n in per.values()):
            paired.extend(per.values())
    counts=[]
    quality=[]
    for method in METHODS:
        subgroup=[r for r in rows if r["method"]==method]
        m=[r for r in paired if r["method"]==method]
        quality.append(dict(method=method,common_paths=len(m),**{k:med(r[k] for r in m)
                            for k in ("first_valid_s","position_mm","orientation_deg","joint_deg","rail_mm")}))
        for b in BUDGETS:
            pool=[r for r in by_budget if r["method"]==method and r["budget_s"]==b]
            counts.append(dict(method=method,budget_s=b,passed=count(pool,"passed"),total=len(pool),
                               med_position_mm=med(r["position_mm"] for r in pool),
                               med_rotation_deg=med(r["orientation_deg"] for r in pool),
                               med_joint_deg=med(r["joint_deg"] for r in pool),
                               med_rail_mm=med(r["rail_mm"] for r in pool),
                               converted=sum(r["converted"] for r in subgroup),
                               raw_invalid=sum(r["pose_candidates_total"]-r["raw_pose_eligible"] for r in subgroup),
                               candidates_valid=sum(r["pose_eligible"] for r in subgroup),
                               candidates_total=sum(r["pose_candidates_total"] for r in subgroup),
                               pose_refinement_median_s=med(r["pose_refinement_s"] for r in subgroup)))
    contrast={}
    for method in METHODS[:2]:
        pairs=[(x[method]["first_valid_s"],x["bounded_tcp"]["first_valid_s"]) for x in scenarios.values()]
        contrast[method]=dict(bounded_only=sum(x is None and y is not None for x,y in pairs),
                              baseline_only=sum(x is not None and y is None for x,y in pairs))
    return rows,traces,by_budget,counts,quality,dict(budgets=counts,common_quality=quality,discordance=contrast)


def e3_e4(tasks):
    gp=available("e3")
    audit=available("audit")
    plans={f.parent.name:read(f) for f in (OUT/"rescue").glob("*/plan.json")}
    rescue=available("rescue")
    mesh=[];modules=[];repair=[];geometry_comparisons=[]
    for t in tasks:
        if t not in gp:
            continue
        a=gp[t]
        h=audit.get(t,{})
        if h:
            assert h["source_sha256"]==sha(OUT/"e3"/t/"result.json")
        point=h.get("configs",{})
        chosen=h.get("selected") or {}
        g={}
        for mode in G:
            route="G2" if mode=="G3" else mode
            p=a["configs"][route]
            x=point.get(route,{})
            n=x.get("nodes",{})
            full=x.get("coarse",{})
            rec=dict(task=t,configuration=mode,source=route,shared_pool_k=p.get("k"),nodes=a["nodes"],
                     raw_path=p["path"],kinematic_pass=p["kinematic_success"],online_node_pass=p["node_pass"],
                     independent_node_pass=(p["kinematic_success"] and n["passed"]) if n else (False if h else None),
                     interval_pass=full.get("passed"),interval_rejections=None,
                     **subset(n,("arm_source_mm","arm_lod_mm","arm_self_mm","gun_source_mm","gun_lod_mm","gun_self_mm")),
                     **subset(full,("arm_source_lower_mm","arm_lod_lower_mm","gun_source_lower_mm","gun_lod_lower_mm",
                                    "gun_self_lower_mm","containment_pass","gun_unresolved","arm_unresolved",
                                    "arm_queries","gun_queries")),
                     stage_seconds=(full.get("seconds") if mode=="G3" else p["stage_seconds"]),
                     online_postcheck_seconds=p.get("postcheck_seconds"),fcl_node_seconds=x.get("incremental_node_seconds"),
                     qualification_seconds=p.get("qualification",{}).get("seconds"),
                     checked_candidates=p.get("qualification",{}).get("checked"),
                     augmentation_seconds=p.get("augmentation_seconds"),missing_qualified_layers=(
                         sum(z["candidates"]==0 for z in p["layers"]) if "layers" in p else None),
                     bottleneck=p.get("bottleneck"),strict_gun_bound_failed_nodes=a["gun_pose_bound_failed_nodes"],
                     exact_target_gun_min_mm=a["gun_exact_minimum_at_target_mm"],joint_step_ratio=p.get("step_ratio"))
            if mode=="G3":
                rec["interval_pass"]=bool(full.get("passed")) if h else None
                rec["interval_rejections"]=bool(rec["independent_node_pass"] and not rec["interval_pass"]) if h else None
            mesh.append(rec)
            g[mode]=rec
        n=g["G0"];m=g["G2"]
        gain=m["independent_node_pass"] and not n["independent_node_pass"]
        if gain or (g["G2"]["independent_node_pass"] and not g["G1"]["independent_node_pass"]):
            repair.append(dict(task=t,recovered_over_G0=bool(gain),
                               recovered_over_G1=not g["G1"]["independent_node_pass"],
                               augmented=m["shared_pool_k"]>64,interval_pass=g["G3"]["interval_pass"],
                               **{key+"_G0":n[key] for key in ("arm_source_mm","arm_lod_mm","gun_source_mm","gun_lod_mm")},
                               **{key+"_G2":m[key] for key in ("arm_source_mm","arm_lod_mm","gun_source_mm","gun_lod_mm")}))
        if n["arm_source_mm"] is not None and m["arm_source_mm"] is not None:
            for kind in ("arm_source_mm","arm_lod_mm","gun_source_mm","gun_lod_mm"):
                geometry_comparisons.append(dict(task=t,quantity=kind,G0=n[kind],G2=m[kind],delta=m[kind]-n[kind]))
        rr=rescue.get(t,{})
        rp=plans.get(t,{})
        base=read(OUT/"e2"/t/"flange"/"result.json")
        bounded=read(OUT/"e2"/t/"bounded_tcp"/"result.json")
        if chosen or rr.get("passed"):
            failure=None
        elif a["gun_pose_bound_failed_nodes"]:
            failure="strict_pose_fixed_standoff_gun_clearance"
        elif not h:
            failure="awaiting_independent_audit"
        elif rr.get("reason") in ("dense_interval_budget_exhausted","dense_geometry_rejected"):
            failure=rr["reason"]
        elif g["G2"]["missing_qualified_layers"]:
            failure="learned_candidate_layers_empty"
        elif not g["G2"]["kinematic_pass"]:
            failure="continuous_graph_or_tcp_gate"
        elif not g["G3"]["interval_pass"]:
            failure="independent_coarse_geometry"
        else:
            failure="dense_projection_or_geometry"
        modules.append(dict(task=t,raw_dp=base["trace"][0]["success"],flange_lm=base["first_valid_s"] is not None,
                            bounded_tcp_lm=bounded["first_valid_s"] is not None,
                            flange_lm_called=any(r["stage"]!="initial_DP" for r in base["trace"]),
                            bounded_tcp_lm_called=any(r["stage"]!="initial_DP" for r in bounded["trace"]),
                            bounded_gains_over_flange=bounded["first_valid_s"] is not None and base["first_valid_s"] is None,
                            flange_node_pass=a["configs"]["base"]["node_pass"],
                            bounded_node_pass=a["configs"]["bounded"]["node_pass"],
                            geometry_G0_node=g["G0"]["independent_node_pass"],geometry_G1_node=g["G1"]["independent_node_pass"],
                            geometry_G2_node=g["G2"]["independent_node_pass"],geometry_G3_interval=g["G3"]["interval_pass"],
                            geometry_missing_layers=g["G2"]["missing_qualified_layers"],
                            learned_dense_pass=bool(chosen) if h else None,learned_selected=chosen.get("origin"),
                            dense_projection_attempted=bool(a["dense"]),
                            learned_dense_projection_seconds=chosen.get("seconds"),
                            strict_gun_bound_fail=a["gun_pose_bound_failed_nodes"]>0,
                            strict_gun_bound_fail_nodes=a["gun_pose_bound_failed_nodes"],
                            analytic_attempted=rp.get("attempted"),analytic_plan_result=rp.get("geometry_precheck"),
                            analytic_full_geometry=rr.get("passed"),analytic_seconds=rp.get("seconds"),
                            analytic_reason=rr.get("reason"),v6_strict_geometry=bool(chosen or rr.get("passed")),
                            strict_failure=failure,
                            minimal_source_gun_at_exact_target_mm=a["gun_exact_minimum_at_target_mm"]))
    summary=[]
    for mode,rs in group(mesh,"configuration").items():
        interval_rows=[r for r in rs if r["arm_queries"] is not None]
        summary.append(dict(configuration=mode,total=len(rs),positive_kinematic=count(rs,"kinematic_pass"),
                            node_pass=count(rs,"independent_node_pass"),
                            interval_pass=count(rs,"interval_pass") if interval_rows or mode=="G3" else None,
                            interval_audits=len(interval_rows),
                            interval_rejections=count(rs,"interval_rejections"),
                            stage_median_s=med(r["stage_seconds"] for r in rs),
                            qualification_median_s=med(r["qualification_seconds"] for r in rs),
                            postcheck_median_s=med(r["online_postcheck_seconds"] for r in rs),
                            with_augmentation=sum(r["augmentation_seconds"] is not None for r in rs),
                            stage_augmented_median_s=med(r["augmentation_seconds"] for r in rs),
                            additional_arm_interval_queries=sum(r["arm_queries"]-r["nodes"] for r in interval_rows),
                            additional_gun_interval_queries=sum(r["gun_queries"]-r["nodes"] for r in interval_rows),
                            paths_with_additional_interval_queries=sum(max(r["arm_queries"],r["gun_queries"])>r["nodes"]
                                                                     for r in interval_rows)))
    totals={k:count(modules,k) for k in (
        "raw_dp","flange_lm","bounded_tcp_lm","bounded_gains_over_flange","flange_node_pass","bounded_node_pass",
        "geometry_G0_node","geometry_G1_node","geometry_G2_node","geometry_G3_interval","learned_dense_pass",
        "strict_gun_bound_fail","analytic_attempted","analytic_plan_result","analytic_full_geometry","v6_strict_geometry")}
    totals["learned_selected"]=dict(Counter(r["learned_selected"] for r in modules if r["learned_selected"]))
    totals["strict_failures"]=dict(Counter(r["strict_failure"] for r in modules if r["strict_failure"]))
    totals["G2_recovered_over_G0"]=count(repair,"recovered_over_G0")
    totals["G2_recovered_over_G1"]=count(repair,"recovered_over_G1")
    totals["G0_only_nodes"]=sum(r["geometry_G0_node"] is True and r["geometry_G2_node"] is False for r in modules)
    totals["G1_only_nodes"]=sum(r["geometry_G1_node"] is True and r["geometry_G2_node"] is False for r in modules)
    totals["dual_path_minima_median_delta_mm"]={k:med(r["delta"] for r in rs)
                                               for k,rs in group(geometry_comparisons,"quantity").items()}
    return mesh,summary,modules,repair,geometry_comparisons,totals


def e5(tasks,modules):
    p=OUT/"final_selection.json"
    if not p.exists():
        p=OUT/"selection_live.json"
    existing=read(p)["rows"] if p.exists() else {}
    by_id={r["task"]:r for r in modules}
    rows=[]
    for t in tasks:
        if t not in existing:
            continue
        r=existing[t]
        check=OUT/"isaac"/r["role"]/t/"validation.json"
        assert sha(check)==r["validation_sha256"]
        ray=r.get("ray",{})
        if r["origin"]=="process_adjusted" and r["mode"]=="v54" and not ray:
            f=V54/"rays_adjusted"/t/(r["key"]+".json")
            ray=read(f) if f.exists() else {}
        if "first" in ray:
            assert ray["command_sha256"]==r["command_sha256"]
            values=[v[0] for v in ray["first"] if v is not None]
            ray=dict(nodes=len(ray["first"]),hit_nodes=len(values),early_nodes=sum(v<-.1 for v in values),
                     median_first_mm=med(values))
        row=dict(task=t,robot=t.split("_")[0],**subset(r,(
                 "origin","key","mode","strict_pose","states","geometry_pass","isaac_pass","isaac_position_mm",
                 "isaac_rotation_deg","original_position_mm","original_rotation_deg","spray_axis_delta_deg",
                 "distance_min_mm","distance_max_mm","spin_parameter_min","spin_parameter_max","tilt_parameter_min",
                 "tilt_parameter_max","drag_parameter_min","drag_parameter_max","gun_source_lower_mm","gun_lod_lower_mm",
                 "gun_self_lower_mm","arm_source_lower_mm","arm_lod_lower_mm","command_sha256","measurement_sha256")),
                 accepted=r["geometry_pass"] and r["isaac_pass"])
        if row["arm_source_lower_mm"] is None:
            g=read(ROOT/r["geometry_record"])
            arm=g.get("arms",g.get("arm"))
            lower=arm["dense"].get("lower_mm",arm["dense"].get("distances_mm"))
            row.update(arm_source_lower_mm=lower["source"],arm_lod_lower_mm=lower["lod"])
        row.update({"ray_"+k:v for k,v in ray.items() if not isinstance(v,(list,dict))})
        row["V6_gun_bound_failed_nodes"]=by_id.get(t,{}).get("strict_gun_bound_fail_nodes")
        rows.append(row)
    totals=Counter(r["origin"] for r in rows if r["accepted"])
    by_robot=[dict(robot=k,tasks=len(rs),passed=count(rs,"accepted"),strict=count(rs,"strict_pose"),
                   replay_states=sum(r["states"] for r in rs),
                   max_position_mm=max(r["isaac_position_mm"] for r in rs),
                   max_rotation_deg=max(r["isaac_rotation_deg"] for r in rs)) for k,rs in group(rows,"robot").items()]
    summary=dict(actual_replays=len(rows),accepted=count(rows,"accepted"),strict=count(rows,"strict_pose"),
                 states=sum(r["states"] for r in rows),contributions=dict(totals),robots=by_robot,
                 worst_isaac_position_mm=max((r["isaac_position_mm"] for r in rows),default=None),
                 worst_isaac_rotation_deg=max((r["isaac_rotation_deg"] for r in rows),default=None),
                 minimum_gun_source_lower_mm=min((r["gun_source_lower_mm"] for r in rows),default=None),
                 minimum_gun_lod_lower_mm=min((r["gun_lod_lower_mm"] for r in rows),default=None))
    return rows,by_robot,summary


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--partial",action="store_true")
    args=p.parse_args()
    tasks=[r["task"] for r in task_population()]
    er,ep,eb,es=e1(tasks)
    lr,lt,lb,ls,lq,summary2=e2(tasks)
    gr,gs,mr,rr,gc,summary4=e3_e4(tasks)
    ar,ab,final=e5(tasks,mr)
    sensitivity=[]
    for config,rs in group([r for r in gr if r["configuration"]!="G3"],"configuration").items():
        for margin in (0,5,10,20):
            slots=[r for r in rs if r["kinematic_pass"] and r["arm_source_mm"] is not None]
            qualified=[r for r in slots if min(r[k] for k in ("arm_source_mm","arm_lod_mm","gun_source_mm",
                                                              "gun_lod_mm"))>margin
                       and min(r["arm_self_mm"],r["gun_self_mm"])>0]
            sensitivity.append(dict(configuration=config,threshold_mm=margin,total=len(rs),
                                    candidate_paths_with_node_metrics=len(slots),node_pass=len(qualified)))
    frames=dict(e1_task_results=er,e1_paired_times=ep,e1_budget=eb,e2_task_results=lr,e2_trace=lt,
                e2_by_task_and_budget=lb,e2_budget=ls,e2_paired_quality=lq,e3_task_results=gr,e3_configurations=gs,
                e3_recovered=rr,e3_paired_clearance=gc,e3_node_clearance_sensitivity=sensitivity,
                e4_modules=mr,e4_failure_diagnostics=[r for r in mr if r["strict_failure"]],
                e5_task_results=ar,e5_robot_summary=ab)
    tests=(OUT/"tests.log").read_text(errors="replace") if (OUT/"tests.log").exists() else ""
    counts=dict(e1_methods=len(er),e1_geometry=count(er,"geometry_postcheck_present"),e2_methods=len(lr),
                e3_configurations=len(gr),e4_tasks=len(mr),e5_replays=len(ar),
                analytic_audit=len(available("rescue")))
    same_asset=specification()
    public_spec={k:v for k,v in same_asset.items() if k!="tools"}
    summary=dict(complete=not args.partial,population=len(tasks),coverage=counts,configuration=public_spec,
                 E1=es,E2=summary2,E3=gs,E4=summary4,E5=final,
                 upstream_tests=next((line.strip() for line in reversed(tests.splitlines()) if " passed" in line),None),
                 v55_control_sha256=sha(V55/"final_selection.json"))
    if args.partial:
        dest=OUT/"partial"
    else:
        assert tuple(counts.values())==(324,324,486,648,162,162,162),counts
        assert (OUT/"audit_done.json").exists() and (OUT/"e1_geometry_done.json").exists()
        assert (OUT/"isaac/session/completed.json").exists() and (OUT/"rescue_done.json").exists()
        assert read(OUT/"isaac/session/execution.json")["exit_code"]==0
        assert summary["upstream_tests"] and "failed" not in summary["upstream_tests"]
        dest=PUBLIC
    for name,rs in frames.items():
        if rs:
            table(dest/(name+".csv"),rs)
    write(dest/"summary.json",summary)
    print(counts,flush=True)

if __name__=="__main__":
    main()
