"""Pair the saved V6 streams with the zero-step E1 run, without filling censored times."""
import argparse
from collections import Counter
import numpy as np

from industrial_cppflow.evaluation import evaluate_path
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.robot import SerialRobot
from sec43_experiment import (OUT, ROOT, PUBLIC, V6, URDF, Target, check, task_population,
                              read, write, sha, validate)
from sec43_fk import csvrows
from v6_common import table, BUDGETS

FROZEN = ROOT / "results/aggregate/v6"
METHODS = ("Numeric", "Untrained", "Ours")
CHECKS = (5, 10, 15, 25, 50, 75)


def eligibility(x, max_lm):
    """True/False if the first pool decides before the count cutoff. None if time-censored."""
    if not x["rounds"]:
        return None
    n = 0
    for t in x["trace"]:
        if t["stage"] == "LM":
            n += 1
        if t["seconds"] > 50:
            return None
        if t["success"]:
            return True
        if n >= max_lm or t["stage"] == "LM_return":
            return False
    return None


def verify(y, folder, target, robot, method):
    assert y["method"] == ("numeric" if method == "Numeric" else "flow")
    assert y["task"] == target.task and y["nodes"] == target.n
    assert y["target_sha256"] == target.row["target_sha256"]
    t = y["first_valid_s"]
    assert next((z["seconds"] for z in y["trace"] if z["success"] and z["seconds"] <= 50), None) == t
    assert (t is not None) == y["kinematic_success"]
    if method != "Numeric":
        assert y["rounds"][0]["candidate_batch"] == 175
        assert sha(folder/"shared.npz") == y["detail"]["shared_sha256"]
        assert all(z["cumulative"] == 175 + i*125 for i, z in enumerate(y["rounds"]))
    if t is not None:
        assert 0 < t <= y["elapsed_s"] and y["metrics"]["success"]
        assert sha(folder/"path.npz") == y["detail"]["path_sha256"]
        with np.load(folder/"path.npz") as d:
            assert np.array_equal(d["T_F_TCP"], target.tool)
            assert np.array_equal(d["nominal_tcp_target"], target.tcp)
            assert str(d["source_target_sha256"]) == y["target_sha256"]
            q = d["q"]
        limits = robot.limits.copy()
        limits[0] = target.rail
        independent_fk = tool_poses(robot.fk(q), target.tool)
        verdict = evaluate_path(q, target.tcp, independent_fk, limits, scene="kinematics_debug")
        assert verdict["success"], (method, target.task, verdict)


def failed(x):
    if x["kinematic_success"]:
        return ""
    if not x["trace"]:
        return "continuation_incomplete"
    last = [t for t in x["trace"] if t["seconds"] <= 50]
    if not last:
        return "no_check_in_budget"
    conditions = last[-1].get("conditions", {})
    return "+".join(k for k in ("pose", "limits", "continuity") if not conditions.get(k, True)) or "nonfinite"


def task_row(x, label, folder):
    first, rounds, trace = x["first_valid_s"], x["rounds"], x["trace"]
    meta = read(folder/"run.json") if label == "Untrained" else {}
    details = dict(task=x["task"], method=label, nodes=x["nodes"], first_valid_s=first,
                   success=x["kinematic_success"], elapsed_s=x["elapsed_s"],
                   last_in_budget_failure=failed(x), new_gpu=meta.get("gpu"), new_phase=meta.get("stage"),
                   record_sha256=sha(folder/"result.json"))
    if rounds:
        dp = trace[0]
        details.update(rounds=len(rounds), generated_per_node=rounds[-1]["cumulative"],
                       generation_s=sum(r["sample_seconds"] for r in rounds),
                       dp_s=sum(r["dp_seconds"] for r in rounds),
                       first_generation_s=rounds[0]["sample_seconds"], first_dp_s=rounds[0]["dp_seconds"],
                       first_dp_position_mm=dp["position_mm"], first_dp_orientation_deg=dp["orientation_deg"],
                       first_dp_joint_deg=dp["joint_deg"], first_dp_rail_mm=dp["rail_mm"],
                       first_dp_pose_pass=dp["conditions"]["pose"],
                       first_dp_continuous=dp["conditions"]["continuity"],
                       lm_checks=sum(t["stage"] == "LM" for t in trace),
                       first_pool_solved=first is not None and len(rounds)==1)
        details.update({f"first_pool_by_lm_{n}": eligibility(x, n) for n in CHECKS})
    return details


def compare(times, scope, ref):
    a, b = times["Ours"], times[ref]
    shared = sorted(a.keys() & b.keys())
    paired = [dict(task=t, reference=ref, reference_s=b[t], trained_s=a[t],
                   ratio=b[t]/a[t], trained_faster=a[t]<b[t]) for t in shared]
    return dict(scope=scope, reference=ref, both=len(shared), trained_only=len(a)-len(shared),
                reference_only=len(b)-len(shared), neither=(162 if scope=="All" else 24)-len(a.keys() | b.keys()),
                faster=sum(p["trained_faster"] for p in paired),
                equal=sum(p["reference_s"] == p["trained_s"] for p in paired),
                reference_median_s=float(np.median([b[t] for t in shared])),
                trained_median_s=float(np.median([a[t] for t in shared])),
                median_paired_ratio=float(np.median([p["ratio"] for p in paired]))), paired


def describe(records, dest, pilot):
    scopes = ["R12"] if pilot else ["All", "R12"]
    tasks, budgets, paired, pair_summary, curve, fixed_lm, dp, by_robot = [], [], [], [], [], [], [], []
    for t, methods in records.items():
        tasks.extend(methods.values())
    table(dest/"path_tasks.csv", tasks)
    outcomes = []
    for t, row in records.items():
        a, b = row["Ours"]["success"], row["Untrained"]["success"]
        group = {(True,True):"both", (True,False):"trained_only",
                 (False,True):"untrained_only", (False,False):"neither"}[a,b]
        outcomes.append(dict(task=t, nodes=row["Ours"]["nodes"], weight_pair=group,
                             **{name+"_s": row[name]["first_valid_s"] for name in METHODS},
                             gpu_new=row["Untrained"]["new_gpu"]))
    table(dest/"path_outcomes.csv", outcomes)
    for scope in scopes:
        keys = [t for t in records if scope == "All" or t.startswith("R12_")]
        n = len(keys)
        assert n == (162 if scope=="All" else 24)
        times = {}
        for name in METHODS:
            values = [records[t][name] for t in keys]
            times[name] = {x["task"]: x["first_valid_s"] for x in values if x["success"]}
            seq = sorted(times[name].values())
            for b in BUDGETS:
                success = sum(s <= b for s in seq)
                budgets.append(dict(scope=scope, method=name, budget_s=b, solved=success, total=n, rate=success/n))
            if scope == scopes[0]:
                for s in sorted(set([0, *seq, 50])):
                    count = sum(time <= s for time in seq)
                    curve.append(dict(method=name, time_s=s, solved=count, total=n, rate=count/n))
                for group in sorted({t[:3] for t in keys}):
                    subset = [x for x in values if x["task"].startswith(group)]
                    by_robot.append(dict(robot=group, method=name, paths=len(subset),
                                         nodes=sum(x["nodes"] for x in subset),
                                         solved=sum(x["success"] for x in subset)))
            if name != "Numeric":
                dp.append(dict(scope=scope, method=name, n=n,
                         mean_initial_max_position_mm=np.mean([x["first_dp_position_mm"] for x in values]),
                         mean_initial_max_orientation_deg=np.mean([x["first_dp_orientation_deg"] for x in values]),
                         mean_first_generation_s=np.mean([x["first_generation_s"] for x in values]),
                         mean_first_dp_s=np.mean([x["first_dp_s"] for x in values]),
                         initially_continuous=sum(x["first_dp_continuous"] for x in values),
                         initial_pose_pass=sum(x["first_dp_pose_pass"] for x in values),
                         solved_first_pool=sum(x["first_pool_solved"] for x in values),
                         solved_after_augments=sum(v["success"] and v["rounds"]>1 for v in values)))
        for ref in METHODS[:-1]:
            summary, points = compare(times, scope, ref)
            pair_summary.append(summary)
            if scope == scopes[0]:
                paired += points
        for limit in CHECKS:
            key = f"first_pool_by_lm_{limit}"
            a, b = ([records[t][m][key] for t in keys] for m in ("Ours", "Untrained"))
            obs = [(i,j) for i,j in zip(a,b) if i is not None and j is not None]
            fixed_lm.append(dict(scope=scope, lm_checks=limit, paired_observable=len(obs),
                                 censored=n-len(obs), trained=sum(i for i,j in obs),
                                 untrained=sum(j for i,j in obs), trained_only=sum(i and not j for i,j in obs),
                                 untrained_only=sum(j and not i for i,j in obs)))
        if scope == "All":
            previous = csvrows(FROZEN/"e1_paired_times.csv")
            assert len(previous) == len([p for p in paired if p["reference"] == "Numeric"]) == 139
            for p in previous:
                for key, name in [("numeric_s", "Numeric"), ("flow_s", "Ours")]:
                    assert times[name][p["task"]] == float(p[key])
            for x in csvrows(FROZEN/"e1_budget.csv"):
                label = "Ours" if x["method"] == "flow" else "Numeric"
                assert sum(v <= float(x["budget_s"]) for v in times[label].values()) == int(x["kinematic_pass"])
    for filename, data in [("path_budgets", budgets), ("fig04b_events", curve), ("fig04c_pairs", paired),
                           ("paired_summary", pair_summary), ("first_pool_lm", fixed_lm),
                           ("first_dp_summary", dp), ("by_robot", by_robot)]:
        table(dest/(filename+".csv"), data)
    fails = Counter(x["last_in_budget_failure"] for x in tasks if not x["success"] and x["method"]=="Untrained")
    write(dest/"path_audit.json", dict(tasks=len(records), nodes=sum(m["Ours"]["nodes"] for m in records.values()),
           verified_independent_fk=sum(x["success"] for x in tasks), new_failures_last_in_budget=dict(fails),
           hashes={p.name:sha(p) for p in FROZEN.glob("e1*.csv")}))
    print(len(tasks), "task-method rows", pair_summary, fails)


def main(pilot):
    check()
    spec = read(V6/"specification.json")
    frozen = {(x["task"], x["method"]): x for x in csvrows(FROZEN/"e1_task_results.csv")}
    assert len(frozen) == 324
    robot = SerialRobot(URDF)
    records = {}
    for row in task_population():
        t = row["task"]
        if pilot and not t.startswith("R12_"):
            continue
        target = Target(row, spec["tools"])
        records[t] = {}
        for name, method in [("Ours", "flow"), ("Numeric", "numeric"), ("Untrained", None)]:
            if method:
                folder = V6/"e1"/t/method
                x = read(folder/"result.json")
                f = frozen[t, method]
                assert x["first_valid_s"] == (float(f["first_valid_s"]) if f["first_valid_s"] else None)
                assert x["elapsed_s"] == float(f["elapsed_s"]) and x["nodes"] == int(f["nodes"])
                assert x["kinematic_success"] == (f["kinematic_success"] == "True")
            else:
                folder = OUT/"paths"/t
                x = validate(row, folder, "pilot" if t.startswith("R12_") else "extend")
            verify(x, folder, target, robot, name)
            records[t][name] = task_row(x, name, folder)
    if not pilot:
        assert sum(m["Ours"]["nodes"] for m in records.values()) == 5796
    describe(records, OUT/"pilot_audit" if pilot else PUBLIC, pilot)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--pilot", action="store_true")
    main(p.parse_args().pilot)
