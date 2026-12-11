"""Independent collision and TCP acceptance for every proposed final command."""
import argparse
from functools import partial
import multiprocessing as mp
import time

import numpy as np
import v54_audit
import v6_audit
from industrial_cppflow.geometry import angular_distance, matrix_pose
from v5_audit_global import audit as arm_audit
from v5_common import read, write
from v5_containment import ContainmentScene
from v54_geometry import Geometry
from v54_mount import check_mount
from v55_model import Process
from v55_plan import PARAM_STEP, process_delta, sampled_goal, tool_poses_variable
from v55_search import MODES
from v6_common import SCALE, Target
from v61_common import OUT, POLICY, configuration, evidence, task_dir
from v62_timing import Span, clock, enabled, flush, journaled, mark, stage_for


@journaled
def bound(row, request):
    observation = Span(row["task"], "3", "independent_fixed_tool_bound",
                       queued=request.get("dispatch_mono_ns"), nodes=len(request["nodes"]))
    start = time.perf_counter()
    target = Target(row, config["tools"])
    geo.base(target.base)
    indices = request["nodes"]
    distances = geo.targets(target.tcp[indices], target.tool).min(axis=1)
    upper = distances + request["slack_m"]
    answer = dict(proven=bool((upper <= .020).any()), witness_nodes=indices,
                  observed_m=distances.tolist(), upper_m=upper.tolist(),
                  seconds=time.perf_counter()-start, completed_at=time.time())
    write(task_dir(target.task) / "bound.json", answer)
    observation.result(answer["proven"], blocked_nodes=int((upper <= .020).sum()))
    observation.finish()
    return target.task, "fixed_gun_bound", answer["proven"]


def validate_process(target, cmd, mode):
    process = Process(target.task, target.data)
    limits = geo.scene.robot.limits.copy()
    limits[0] = target.rail
    q, indices = cmd["q"], cmd["node_indices"]
    params = cmd["process_parameters"]
    nominal = cmd["nominal_tcp_target"]
    (low, high), cap = MODES["fixed180" if mode == "catalog180" else mode]
    references = []
    goals = []
    for j, alpha in cmd["sample_mapping"]:
        j = int(j)
        _, orig, goal = sampled_goal(process, j, alpha, params[indices[j]], params[indices[j + 1]])
        references.append(orig)
        goals.append(matrix_pose(goal))
    references = np.asarray(references)
    goals = np.asarray(goals)
    assert np.allclose(references[:, :3], cmd["original_tcp_target"][:, :3], rtol=0, atol=1e-9)
    assert angular_distance(references[:, 3:], cmd["original_tcp_target"][:, 3:]).max() < 1e-8
    assert np.allclose(goals[:, :3], nominal[:, :3], rtol=0, atol=1e-9)
    assert angular_distance(goals[:, 3:], nominal[:, 3:]).max() < 1e-8
    assert np.array_equal(params[:, 0], cmd["distance_mm"])
    achieved = tool_poses_variable(geo.scene.robot.fk(q), target.tool, params[:, 0])
    pos = float(np.linalg.norm(achieved[:, :3] - goals[:, :3], axis=1).max() * 1000)
    rot = float(np.rad2deg(angular_distance(achieved[:, 3:], goals[:, 3:])).max())
    valid = (
        pos <= .1 and rot <= .1 and ((q >= limits[:, 0]) & (q <= limits[:, 1])).all()
        and (abs(np.diff(q, axis=0)) <= np.r_[.002, np.repeat(np.deg2rad(.5), 6)]).all()
        and (abs(np.diff(q[indices], axis=0)) <= SCALE).all()
        and (abs(process_delta(params[indices[1:]], params[indices[:-1]])) <= PARAM_STEP + 1e-7).all()
        and low - 1e-7 <= params[:, 0].min() <= params[:, 0].max() <= high + 1e-7
        and np.linalg.norm(params[:, 2:], axis=1).max() <= cap + 1e-7
    )
    return dict(passed=bool(valid), position_mm=pos, rotation_deg=rot, states=len(q),
                min_work_distance_mm=float(params[:, 0].min()), max_work_distance_mm=float(params[:, 0].max()),
                max_tilt_deg=float(np.linalg.norm(params[:, 2:], axis=1).max()),
                max_process_orientation_delta_deg=float(np.rad2deg(
                    angular_distance(goals[:, 3:], references[:, 3:])).max()))


@journaled
def audit(row, record):
    task = row["task"]
    phase = stage_for(record["source"], record["mode"])
    observation = Span(task, phase, "independent_geometry", role="envelope",
                       queued=record.get("dispatch_mono_ns"), key=record["key"], mode=record["mode"])
    start = time.perf_counter()
    target = Target(row, config["tools"])
    x = evidence(record)
    assert str(x["source_target_sha256"]) == target.row["target_sha256"] == record["originating_target_sha256"]
    assert np.array_equal(x["T_C_B0"], target.base) and np.array_equal(x["T_C_O"], target.data["T_C_O"])
    assert np.array_equal(x["T_F_TCP"], target.tool)
    folder = task_dir(target.task) / record["key"]
    strict = record["mode"] == "strict"
    with Span(task, phase, "audit_tcp", key=record["key"], states=len(x["q"])) as e:
        metric = v6_audit.validate_dense(target, x) if strict else validate_process(target, x, record["mode"])
        e.result(metric["passed"], states=metric["states"], position_mm=metric["position_mm"],
                 rotation_deg=metric["rotation_deg"])
    if strict:
        metric.update(min_work_distance_mm=180., max_work_distance_mm=180.,
                      max_tilt_deg=0., max_process_orientation_delta_deg=0.)
    partitions = {}
    if metric["passed"]:
        for level, q in (("dense", x["q"]), ("coarse", x["q"][x["node_indices"]])):
            with Span(task, phase, "geometry_interval", key=record["key"], level=level,
                      states=len(q), intervals=len(q)-1) as e:
                partitions[level] = v6_audit.intervals(dict(x, q=q), folder / level,
                                                      target.task + "_" + record["key"] + "_" + level,
                                                      contain=True, mount=mount["passed"])
                e.result(partitions[level]["passed"], states=len(q),
                         arm_queries=partitions[level]["arm_queries"], gun_queries=partitions[level]["gun_queries"])
            if not partitions[level]["passed"]:
                break
    gun_rejected = any(min(p["gun_source_lower_mm"], p["gun_lod_lower_mm"]) <= 20. for p in partitions.values())
    result = dict(command_sha256=record["command_sha256"], metric=metric, checks=partitions,
                  passed=len(partitions) == 2 and all(p["passed"] for p in partitions.values()),
                  gun_rejected=gun_rejected, seconds=time.perf_counter()-start, completed_at=time.time())
    write(folder / "audit.json", result)
    observation.result(result["passed"], paths=int(result["passed"]), states=len(x["q"]),
                       certificates=len(partitions), sha256=record["command_sha256"])
    observation.finish()
    mark(task, phase, "audit_completed", passed=result["passed"], key=record["key"],
         sha256=record["command_sha256"])
    return target.task, record["key"], result["passed"]


def main():
    global geo, config, mount
    a = argparse.ArgumentParser()
    a.add_argument("--workers", type=int, default=24)
    args = a.parse_args()
    config = configuration()
    rows = {r["task"]: r for r in config["tasks"]}
    with Span(None, "batch", "audit_geometry_setup"):
        geo = Geometry()
    started = time.perf_counter()
    with Span(None, "batch", "mount_check") as e:
        mount = check_mount(geo)
        e.result(mount["passed"], contacts=mount["observed_contacts"])
    write(OUT / "mount_check.json", dict(mount, seconds=time.perf_counter()-started))
    if not mount["passed"]:
        raise ValueError("The freshly checked link-6 mounting pair did not pass")
    v54_audit.geometry = geo
    v6_audit.geo = geo
    v6_audit.inc = ContainmentScene()
    v6_audit.arm_audit = partial(arm_audit, max_seconds=POLICY["arm_audit_seconds"],
                                max_queries=POLICY["arm_audit_queries"])
    flush()
    jobs = {}
    seen = set()

    def dispatched(record, task, phase, key):
        if enabled():
            stamp = clock()
            record["dispatch_mono_ns"] = stamp[1]
            mark(task, phase, "audit_dispatched", at=stamp, key=key,
                 submitted_mono_ns=record["submitted_mono_ns"])
        return record

    with mp.get_context("fork").Pool(args.workers) as pool:
        while True:
            for t, row in rows.items():
                if len(jobs) >= 2 * args.workers:
                    break
                folder = task_dir(t)
                f = folder / "bound_request.json"
                if f.exists() and not (folder / "bound.json").exists() and f not in seen:
                    jobs[f] = pool.apply_async(bound, (row, dispatched(read(f), t, "3", "fixed_gun_bound")))
                    seen.add(f)
                for f in folder.glob("*/request.json"):
                    if f not in seen and not f.with_name("audit.json").exists():
                        record = read(f)
                        phase = stage_for(record["source"], record["mode"])
                        jobs[f] = pool.apply_async(audit, (row, dispatched(record, t, phase, record["key"])))
                        seen.add(f)
            flush()
            for k, value in list(jobs.items()):
                if value.ready():
                    print("AUDIT", *value.get(), flush=True)
                    del jobs[k]
            if (not jobs and (OUT / "profile_repair_done.json").exists()
                    and all((task_dir(t) / "selection.json").exists() for t in rows)
                    and all(p.with_name("audit.json").exists()
                            for p in OUT.glob("tasks/*/*/request.json"))):
                break
            time.sleep(2)
    write(OUT / "audit_done.json", dict(tasks=len(rows)))
    mark(None, "batch", "audit_worker_completed", tasks=len(rows))
    flush()


if __name__ == "__main__":
    main()
