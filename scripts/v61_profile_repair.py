"""Track exact analytic branches on already-tested process profiles."""
import time

import numpy as np
from v5_common import load, read, sha, write
from v52_local import setup_base
from v53_plan import run
from v55_model import Process
from v55_plan import make_dense
from v6_common import Target
from v61_common import OUT, configuration, rel, request, task_dir
from v61_plan import Planner, process_profiles
from v62_timing import Span, enabled, journaled, mark, stage_for


@journaled
def search_profile(planner, target, folder, mode):
    stage = folder / mode
    checkpoint = stage / "profile_repair.json"
    if checkpoint.exists():
        return None
    p = Process(target.task, target.data)
    limits = planner.serial.limits.copy()
    limits[0] = target.rail
    setup_base(planner.scene, target.base)
    target.configure(planner.robot)
    phase, task = stage_for("process", mode), target.task
    observation = Span(task, phase, "profile_branch", role="envelope", mode=mode, nodes=target.n)
    now = time.perf_counter()
    root = stage / "repair"
    root.mkdir(exist_ok=True)
    with Span(task, phase, "repair_profile_screen", mode=mode, nodes=target.n) as e:
        if mode == "catalog180":
            profiles, _ = planner.catalog(p, root)
        else:
            groups = [load(stage / ("layer_%04d.npz" % j))["candidates"] for j in range(target.n)]
            profiles = process_profiles(groups)
        e.result(bool(profiles), profiles=len(profiles))
    diagnostics = []
    command = None
    for i, profile in enumerate(profiles[:5]):
        key = f"{mode}_{i}"
        d = stage / "flow_targets" / key / (target.task + ".npz")
        f = stage / "flow/plan" / key / target.task / "flow.npz"
        if not d.exists() or not f.exists():
            continue
        data = load(f)
        data["sha256"] = sha(f)
        data["pose_eligible"] = data["eligible"]
        adjusted = dict(target.row, target=rel(d), target_sha256=sha(d))
        counts = data["allowed"].sum(axis=0)
        witness = int(np.argmin(counts))
        attempts = ((target.n // 2, 33), (witness, 65))
        for j, grid in attempts:
            label = f"{key}_{j}_{grid}"
            with Span(task, phase, "analytic_branch_search", role="envelope", mode=mode,
                      profile=i, witness=j, rail_samples=grid, nodes=target.n) as e:
                summary = run(planner.scene, planner.serial, adjusted, label, target.tool, "strict",
                              root=root, pool=data, witness=j, rail_count=grid,
                              trace_stage=phase if enabled() else None)
                e.result(summary["geometry_precheck"], paths=int(summary["geometry_precheck"]),
                         anchors=summary["anchor_valid"], connected_nodes=summary["connected_nodes"])
            diagnostics.append(summary)
            if not summary["geometry_precheck"]:
                continue
            q = load(root / "plan" / label / target.task / "command.npz")
            with Span(task, phase, "densification", mode=mode, profile=i, nodes=target.n) as e:
                cmd = make_dense(p, q["q"][q["node_indices"]], profile, planner.serial, limits, planner.scene)
                e.result(cmd is not None, states=len(cmd["q"]) if cmd is not None else 0)
            if cmd is None:
                continue
            cmd["source_target_sha256"] = target.row["target_sha256"]
            cmd["node_screen_clearance_mm"] = profile[:, 4]
            if not (folder / "selection.json").exists():
                command = request(folder / ("adjusted_profile_" + mode), target, cmd,
                                  "process_analytic", mode, {"profile_branch": time.perf_counter() - now})
            break
        if command is not None or (folder / "selection.json").exists():
            break
    wall = time.perf_counter() - now
    outcome = dict(seconds=wall, trials=diagnostics, command=command)
    write(checkpoint, outcome)
    publish(stage, outcome)
    observation.result(command is not None, paths=int(command is not None), attempts=len(diagnostics))
    observation.finish()
    mark(task, phase, "profile_repair_completed", passed=command is not None, mode=mode,
         paths=int(command is not None))
    print("PROFILE BRANCH", target.task, mode, bool(command), round(wall, 3), flush=True)
    return command


def publish(stage, outcome):
    path = stage / "planned.json"
    record = read(path)
    if "profile_branch" in record["timings"]:
        return
    record["timings"]["profile_branch"] = outcome["seconds"]
    if outcome["command"]:
        record["jobs"].append(outcome["command"])
    write(path, record)


def main():
    config = configuration()
    planner = None
    while True:
        remaining = []
        for row in config["tasks"]:
            folder = task_dir(row["task"])
            if (folder / "selection.json").exists():
                continue
            remaining.append(row["task"])
            f = folder / "variable" / "planned.json"
            if not f.exists() or read(f)["jobs"]:
                continue
            target = Target(row, config["tools"])
            for mode in ("catalog180", "fixed180", "variable"):
                stage = folder / mode
                checkpoint = stage / "profile_repair.json"
                if checkpoint.exists():
                    outcome = read(checkpoint)
                    publish(stage, outcome)
                    command = outcome["command"]
                    if command:
                        verdict = folder / command["key"] / "audit.json"
                        if not verdict.exists() or read(verdict)["passed"]:
                            break
                    continue
                if read(stage / "planned.json")["jobs"]:
                    continue
                if planner is None:
                    planner = Planner(config, target)
                if search_profile(planner, target, folder, mode):
                    break
        if not remaining:
            break
        time.sleep(2)
    write(OUT / "profile_repair_done.json", dict(tasks=len(config["tasks"])))


if __name__ == "__main__":
    main()
