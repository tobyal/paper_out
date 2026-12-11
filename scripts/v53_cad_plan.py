"""Full-window adapted CppFlow under the CAD-driven tool transforms, with a separate analytic fallback."""

import argparse
import csv
import time

import numpy as np
import torch
from cppflow.data_types import Constraints, Problem
from jrl.config import DEVICE
from jrl.utils import set_seed
from v5_common import ROOT, load, population, read, sha, write
from v51_rail_probe import solutions
from v52_local import setup_base
from v53_plan import SCALE, closest, dense_path, run

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import angular_distance, pose_matrix, tool_poses
from industrial_cppflow.learning import load_solver, refine_pose
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.upstream_adapter import (
    industrial_semantics,
    make_sampler,
    physical_dp,
)

OUT = ROOT / "results/v53/cad"
WEIGHTS = ROOT / "checkpoints/abb_v2_capacity12_100k_seed0"


def flow(solver, model, scene, row, key, T, root=OUT, *, trace_stage=None, trace_mode=None):
    from v62_timing import Span

    t = row["task"]
    dest = root / "plan" / key / t
    dest.mkdir(parents=True, exist_ok=True)
    if (dest / "result.json").exists():
        return read(dest / "result.json")
    if (dest / "flow.json").exists():
        prior = read(dest / "flow.json")
        if prior["geometry_precheck"]:
            assert sha(dest / "command.npz") == prior["command_sha256"]
            write(dest / "result.json", prior)
        return prior
    d = load(ROOT / row["target"])
    assert sha(ROOT / row["target"]) == row["target_sha256"]
    ref = tool_poses(d["target"], d["T_F_TCP"])
    flange = tool_poses(ref, np.linalg.inv(T))
    setup_base(scene, d["T_C_B0"])
    robot = solver.robot
    robot._actuated_joint_limits = list(robot.actuated_joints_limits)
    robot._actuated_joint_limits[0] = tuple(d["rail_limits_m"])
    limits = np.asarray(robot.actuated_joints_limits)
    k = 64
    n = len(ref)
    set_seed(1)
    target = torch.tensor(flange, device=DEVICE, dtype=torch.float32)
    prob = Problem(
        Constraints(0.01, 0.1, 7.0, 2.0), target, None, robot, t, "industrial_nominal", [], [], [], []
    )
    sampler = make_sampler(solver, k, 50.0)
    start = time.perf_counter()
    with industrial_semantics("kinematics_debug", lm_damping=0.001):
        with Span(t, trace_stage, "process_seed_ikflow", mode=trace_mode, profile=key,
                  groups=k, nodes=n) as e:
            latent = sampler._sample_latents(k, n)
            raw = torch.stack(sampler._get_k_ikflow_qpaths(target, latent, k))
            if e and raw.is_cuda:
                torch.cuda.synchronize(raw.device)
            e.result(True, groups=k, candidates=k*n)
        tracking = Span(t, trace_stage, "process_seed_tcp_lm", mode=trace_mode, profile=key,
                        groups=k, candidates=k*n)
        with tcp_frame(robot, prob, T):
            Q = refine_pose(robot, raw.reshape(-1, 7), prob.target_path.repeat(k, 1), 40).reshape(k, n, 7)
        lim = torch.as_tensor(limits, device=DEVICE, dtype=Q.dtype)
        Q = Q.clamp(lim[:, 0] + 1e-6, lim[:, 1] - 1e-6)
    q = Q.cpu().numpy()
    tracking.result(True, groups=k, candidates=k*n)
    tracking.finish()
    with Span(t, trace_stage, "process_seed_pose_qualification", mode=trace_mode, profile=key,
              candidates=k*n) as e:
        valid = np.isfinite(q).all(2)
        allowed = np.zeros_like(valid)
        actual = tool_poses(robot.forward_kinematics_klampt(q[valid]), T)
        requested = np.broadcast_to(ref, (k, n, 7))[valid]
        valid[valid.copy()] = (np.linalg.norm(actual[:, :3] - requested[:, :3], axis=1) <= 0.0001) & (
            np.rad2deg(angular_distance(actual[:, 3:], requested[:, 3:])) <= 0.1
        )
        e.result(valid.any(), valid_candidates=int(valid.sum()))
    checked = 0
    with Span(t, trace_stage, "process_seed_geometry_qualification", mode=trace_mode, profile=key,
              candidates=int(valid.sum())) as e:
        for a, j in np.argwhere(valid):
            if time.perf_counter() - start > 50:
                break
            sc, ec, _ = scene.state(q[a, j])
            allowed[a, j] = not (sc or ec)
            checked += 1
        e.result(allowed.any(0).all(), checked=checked, valid_candidates=int(allowed.sum()))
    result = dict(
        task=t,
        config=key,
        task_sha256=row["target_sha256"],
        nodes=n,
        weights=sha(WEIGHTS / "best_weights.pkl"),
        seed=1,
        k=k,
        pose_steps=40,
        pose_valid=int(valid.sum()),
        geometry_checked=checked,
        eligible=int(allowed.sum()),
        gaps=int((~allowed.any(0)).sum()),
        method="IKFlow + 40 TCP LM + physical DP + fixed-rail projection",
        geometry_precheck=False,
    )
    if np.all(allowed.any(0)):
        costs = torch.tensor(np.where(allowed, 0.0, np.inf), device=DEVICE, dtype=Q.dtype)
        with Span(t, trace_stage, "process_seed_dp", mode=trace_mode, profile=key,
                  candidates=int(allowed.sum())) as e, industrial_semantics("kinematics_debug", lm_damping=0.001):
            path = (
                physical_dp(robot, Q, torch.zeros_like(costs), costs).detach().cpu().numpy().astype(float)
            )
            e.result(True, paths=1, states=len(path))
        fixed = model.joints[-1][2]
        off = np.linalg.inv(T) @ np.linalg.inv(fixed)
        with Span(t, trace_stage, "process_seed_fixed_rail_projection", mode=trace_mode, profile=key,
                  nodes=n) as e:
            exact = [
                closest(solutions(pose_matrix(r) @ off, [s[0]], limits), s, limits) for r, s in zip(ref, path)
            ]
            e.result(all(s is not None for s in exact), states=sum(s is not None for s in exact))
        if all(s is not None for s in exact):
            P = np.asarray(exact)
            ratio = float(np.max(np.abs(np.diff(P, axis=0)) / SCALE))
            result["ratio"] = ratio
            if ratio <= 1:
                with Span(t, trace_stage, "densification", mode=trace_mode, profile=key,
                          purpose="seed_path", nodes=n) as e:
                    x = dense_path(P, ref, T, model, limits, fixed, scene)
                    e.result(x is not None, states=len(x["q"]) if x is not None else 0)
                with Span(t, trace_stage, "process_seed_path_screen", mode=trace_mode, profile=key) as e:
                    passed = x is not None and scene.verify_path(P)["passed"] and scene.verify_path(x["q"])["passed"]
                    e.result(passed, paths=int(passed))
                if passed:
                    np.savez_compressed(
                        dest / "command.npz",
                        **x,
                        joint_names=model.names,
                        T_F_TCP=T,
                        T_C_B0=d["T_C_B0"],
                        T_C_O=d["T_C_O"],
                        source_target_sha256=row["target_sha256"],
                    )
                    result.update(geometry_precheck=True, command_sha256=sha(dest / "command.npz"))
        np.savez_compressed(dest / "dp.npz", q=path)
    result.update(seconds=time.perf_counter() - start, mask_interrupted=checked < int(valid.sum()))
    np.savez_compressed(dest / "flow.npz", q=q, eligible=valid, allowed=allowed, raw=raw.cpu().numpy())
    write(dest / "flow.json", result)
    if result["geometry_precheck"]:
        write(dest / "result.json", result)
    print(
        "FLOW", key, t, result["geometry_precheck"], result["gaps"], round(result["seconds"], 2), flush=True
    )
    return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--tool", required=True)
    name = p.parse_args().tool
    design = read(OUT / "design.json")
    obs = read(OUT / "confdata.json")
    matches = {
        k: sum(r["rail_ik"] for r in obs if r["config"] == k)
        for k in design["configurations"]
        if k.startswith("relative_" + name + "_")
    }
    key = max(matches, key=matches.get)
    T = np.array(design["configurations"][key])
    write(
        OUT / ("selection_" + name + ".json"),
        dict(
            tool=name,
            key=key,
            source_rail_reach=matches,
            policy="Maximum pointwise analytical reach at recorded external axis before collision and path planning",
        ),
    )
    tasks = [
        r["task"]
        for r in csv.DictReader((ROOT / "results/aggregate/v52/tool_mapping.csv").open())
        if r["tool"].split("_")[1] == name
    ]
    old = {
        r["task"]: r for r in csv.DictReader((ROOT / "results/aggregate/v52/whole_path_status.csv").open())
    }
    tasks.sort(key=lambda t: old[t]["whole_path_passed"] == "True")
    model = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    solver = load_solver("assets/assumption_robot/robot.urdf", str(WEIGHTS))
    rows = {r["task"]: r for r in population()}
    scene = ClearanceScene(solver.robot, load(ROOT / rows[tasks[0]]["target"])["T_C_B0"], 0.020)
    scene.state(model.limits.mean(1))
    scene.distances(model.limits.mean(1))
    for t in tasks:
        r = flow(solver, model, scene, rows[t], key, T)
        if not r["geometry_precheck"]:
            run(scene, model, rows[t], key, T, "cad", root=OUT)
    write(OUT / ("planned_" + name + ".json"), dict(tasks=tasks, key=key))


if __name__ == "__main__":
    main()
