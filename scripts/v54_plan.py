"""Plan one fixed tool-distance policy with a joint-space DP fallback for process redundancy."""

import argparse
import time

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, population, read, sha, write
from v51_rail_probe import solutions
from v52_local import setup_base
from v53_cad_plan import WEIGHTS, flow, load_solver
from v53_plan import SCALE, closest, run

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import (
    angular_distance,
    matrix_pose,
    pose_matrix,
    slerp,
    tool_poses,
)
from industrial_cppflow.robot import SerialRobot

STUDY = ROOT / "results/v54"
OUT = STUDY
V53 = ROOT / "results/v53"
PRIORITY = ("R12_W007", "R12_W008", "R21_W003", "R22_W018", "R22_W019")


def tool_matrix(name, distance):
    cfg = read(V53 / "uniform/design.json")
    T = np.array(cfg["configurations"]["common_" + name])
    T[:3, 3] += (distance - cfg["chosen"]["offset_mm"]) * 0.001 * T[:3, 2]
    return T


def pose_refs(ref, j, alpha):
    return np.r_[
        (1 - alpha) * ref[j, :3] + alpha * ref[j + 1, :3], slerp(ref[j, 3:], ref[j + 1, 3:], alpha)
    ]


def materialize(row, tag, candidate, original, parameters):
    path = OUT / "derived_targets" / tag / (row["task"] + ".npz")
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        before = load(ROOT / row["target"])
        data = dict(
            before,
            target=candidate,
            T_F_TCP=np.eye(4),
            original_tcp=original,
            process_parameters=parameters,
        )
        np.savez_compressed(path, **data)
    return dict(row, target=path.relative_to(ROOT).as_posix(), target_sha256=sha(path))


def important(t):
    return (t not in PRIORITY, t)


def fixed_path(solver, robot, scene, row, base, tag, ref, params, T):
    original = base["nominal_tcp_target"][base["node_indices"]]
    task = row["task"]
    derived = materialize(row, tag, ref, original, params)
    result = flow(solver, robot, scene, derived, tag, T, root=OUT)
    if not result["geometry_precheck"]:
        result = run(scene, robot, derived, tag, T, "v54 fixed candidate", root=OUT)
    if not result["geometry_precheck"]:
        return None
    incoming = OUT / "plan" / tag / task / "command.npz"
    raw = load(incoming)
    rest = np.array([pose_refs(original, int(j), u) for j, u in raw["sample_mapping"]])
    return dict(
        raw, original_tcp_target=rest, process_parameters=params, source_target_sha256=row["target_sha256"]
    ), result["method"]


def select_chain(scene, robot, refs, T, data, base, mats, values, parameters, margin):
    limits = robot.limits.copy()
    limits[0] = data["rail_limits_m"]
    offset = np.linalg.inv(T) @ np.linalg.inv(robot.joints[-1][2])
    anchor_q = base["q"][base["node_indices"]]
    empty = np.flatnonzero(values.max(0) <= margin)
    if len(empty):
        return None, dict(gun_empty_node=int(empty[0]), gun_empty_count=len(empty))
    deadline = time.monotonic() + 90.0
    layers = []
    scores = []
    predecessors = []
    kinematic_gaps = []
    graph_gap = None
    # First-column nodes can be reached from any allowed branch.
    for j, anchor in enumerate(anchor_q):
        eligible = np.flatnonzero(values[:, j] > margin)
        order = sorted(eligible, key=lambda k: (np.linalg.norm(parameters[k]), -values[k, j]))
        choices = order[:8] + [
            k for k in sorted(eligible, key=lambda k: -values[k, j])[:4] if k not in order[:8]
        ]
        if not choices:
            return None, dict(gun_empty_node=j)
        old_rail = np.r_[
            data["external_axis_m"][j], anchor[0] + np.array([0.0, -0.02, 0.02, -0.06, 0.06, -0.12, 0.12])
        ]
        rails = np.unique(np.clip(np.r_[old_rail, np.linspace(*limits[0], 35)], *limits[0]))
        states = []
        labels = []
        for k in choices:
            candidates = solutions(mats[k, j] @ offset, rails, limits)
            for q in candidates:
                if time.monotonic() > deadline:
                    return None, dict(graph_timeout_node=j, time_budget_s=90)
                self_hit, env_hit, _ = scene.state(q)
                if self_hit or env_hit:
                    continue
                states.append(q)
                labels.append(k)
        if not states:
            kinematic_gaps.append(j)
            return None, dict(kinematic_gaps=kinematic_gaps)
        qs = np.asarray(states)
        labels = np.asarray(labels)
        params = parameters[labels]
        local_cost = (
            0.03 * np.linalg.norm((qs - anchor) / SCALE, axis=1)
            + np.linalg.norm(params, axis=1) / 180.0
            - 0.001 * np.minimum(values[labels, j], 50.0)
        )
        if j == 0:
            cost = local_cost
            parent = np.full(len(qs), -1)
        else:
            prev, prev_labels = layers[-1]
            distances = np.max(np.abs((qs[:, None, :] - prev[None, :, :]) / SCALE), axis=2)
            parameter_delta = params[:, None] - parameters[prev_labels][None, :]
            parameter_delta[:, :, 0] = (parameter_delta[:, :, 0] + 180) % 360 - 180
            allowed = (distances <= 1.0) & (np.max(np.abs(parameter_delta), axis=2) <= 8.0)
            edge = distances**2 + 0.015 * np.linalg.norm(parameter_delta, axis=2)
            total = np.where(allowed, edge + scores[-1][None, :], np.inf)
            parent = total.argmin(1)
            cost = local_cost + np.min(total, axis=1)
            if not np.isfinite(cost).any():
                graph_gap = j
                return None, dict(graph_gap=graph_gap)
        good = np.flatnonzero(np.isfinite(cost))
        layers.append((qs[good], labels[good]))
        scores.append(cost[good])
        predecessors.append(parent[good])
    ids = []
    index = int(scores[-1].argmin())
    for parent in predecessors[::-1]:
        ids.append(index)
        index = int(parent[index])
    ids.reverse()
    chosen = [(qs[i], int(ks[i])) for i, (qs, ks) in zip(ids, layers)]
    return chosen, dict(layer_sizes=[len(qs) for qs, ks in layers])


def refined_dense(chosen, ref, T, robot, data, scene, mats, params):
    Q = np.array([q for q, _ in chosen])
    settings = np.array([params[k] for _, k in chosen])
    new = np.array([matrix_pose(mats[k, j]) for j, (_, k) in enumerate(chosen)])
    effects = np.array(
        [matrix_pose(np.linalg.inv(pose_matrix(a)) @ pose_matrix(b))[3:] for a, b in zip(ref, new)]
    )
    limits = robot.limits.copy()
    limits[0] = data["rail_limits_m"]
    offset = np.linalg.inv(T) @ np.linalg.inv(robot.joints[-1][2])
    for factor in [1, 2, 4]:
        q = [Q[0]]
        goal = [new[0]]
        org = [ref[0]]
        mapping = [[0, 0.0]]
        nodes = [0]
        for j, (a, b) in enumerate(zip(Q, Q[1:])):
            count = (
                max(1, int(np.ceil(np.max(np.abs(b - a) / np.r_[0.0018, np.repeat(np.deg2rad(0.45), 6)]))))
                * factor
            )
            for k in range(1, count + 1):
                u = k / count
                original = pose_refs(ref, j, u)
                T0 = pose_matrix(original)
                dq = slerp(effects[j], effects[j + 1], u)
                T0[:3, :3] = T0[:3, :3] @ Rotation.from_quat(dq[[1, 2, 3, 0]]).as_matrix()
                target = matrix_pose(T0)
                predictor = a * (1 - u) + b * u
                state = (
                    b
                    if k == count
                    else closest(solutions(T0 @ offset, [predictor[0]], limits), predictor, limits)
                )
                if state is None:
                    return None
                q.append(state)
                org.append(original)
                goal.append(target)
                mapping.append([j, u])
            nodes.append(len(q) - 1)
        q = np.array(q)
        goal = np.array(goal)
        fk = robot.fk(q)
        tcp = tool_poses(fk, T)
        if np.max(abs(np.diff(q, axis=0)) / np.r_[0.002, np.repeat(np.deg2rad(0.5), 6)]) > 1:
            continue
        if (
            np.linalg.norm(tcp[:, :3] - goal[:, :3], axis=1).max() > 0.0001
            or np.rad2deg(angular_distance(tcp[:, 3:], goal[:, 3:])).max() > 0.1
        ):
            return None
        if not (scene.verify_path(q)["passed"] and scene.verify_path(q[nodes])["passed"]):
            return None
        return dict(
            q=q,
            poses=fk,
            nominal_tcp_target=goal,
            original_tcp_target=np.array(org),
            sample_mapping=np.array(mapping),
            node_indices=np.array(nodes),
            process_parameters=settings,
            joint_names=robot.names,
            T_F_TCP=T,
            T_C_B0=data["T_C_B0"],
            T_C_O=data["T_C_O"],
        )
    return None


def solve(task, row, entry, distance, solver, robot, scene):
    p = OUT / "attempts" / task
    p.mkdir(parents=True, exist_ok=True)
    if (p / "result.json").exists():
        return
    start = time.perf_counter()
    base_path = ROOT / entry["command"]
    assert sha(base_path) == entry["reference_sha256"]
    base = load(base_path)
    name = entry["config"].split("_")[-1]
    tool = tool_matrix(name, distance)
    main = load(ROOT / row["target"])
    setup_base(scene, main["T_C_B0"])
    original = base["nominal_tcp_target"][base["node_indices"]]
    screen = read(STUDY / "fixed" / task / (f"{distance:g}_0_0_0.json"))
    trials = []
    commands = []

    def record(key, found, requested_min, kind):
        if found is None:
            trials.append(
                dict(key=key, method=kind, status="planning_failed", target_node_min_mm=requested_min)
            )
            return
        value, method = found
        out = p / (key + ".npz")
        value["source_target_sha256"] = row["target_sha256"]
        if out.exists():
            saved = load(out)
            assert set(saved) == set(value) and all(np.array_equal(saved[k], value[k]) for k in saved), key
        else:
            np.savez_compressed(out, **value)
        cmd = dict(
            key=key,
            command=out.relative_to(ROOT).as_posix(),
            digest=sha(out),
            method=method,
            target_node_min_mm=requested_min,
            kind=kind,
        )
        commands.append(cmd)
        write(p / "available.json", dict(task=task, distance_mm=distance, commands=commands))
        trials.append(dict(**cmd, status="planned"))

    if distance == 80:
        commands.append(
            dict(
                key="original",
                command=entry["command"],
                digest=entry["reference_sha256"],
                kind="strict",
                method="V5.3 command reuse",
                target_node_min_mm=screen["minimum_mm"],
            )
        )
        write(p / "available.json", dict(task=task, distance_mm=distance, commands=commands))
    else:
        record(
            f"d{distance:g}",
            fixed_path(
                solver,
                robot,
                scene,
                row,
                base,
                f"d{distance:g}",
                original,
                np.zeros((len(original), 3)),
                tool,
            ),
            screen["minimum_mm"],
            "strict",
        )
    nominal = OUT != STUDY
    spin_file = STUDY / "options" / task / (f"{distance:g}_spin.npz")
    if (screen["minimum_mm"] <= 21 or not commands) and (not nominal or spin_file.exists()):
        # When strict is blocked, keep its full replay as a comparison and search orientations.
        pending = screen["minimum_mm"] <= 21
        while pending and not spin_file.exists() and not (STUDY / "options_done.json").exists():
            time.sleep(3)
        options = [load(spin_file)] if spin_file.exists() else []
        if not nominal and options and (options[0]["distances_mm"].max(0) <= 20).any():
            tilt_file = STUDY / "options" / task / (f"{distance:g}_tilt.npz")
            while not tilt_file.exists() and not (STUDY / "options_done.json").exists():
                time.sleep(3)
            if tilt_file.exists():
                options.append(load(tilt_file))
        if options:
            params = np.concatenate([x["parameters"] for x in options])
            values = np.concatenate([x["distances_mm"] for x in options])
            mats = np.concatenate([x["frames"] for x in options])
            assert all(str(x["source_sha256"]) == entry["reference_sha256"] for x in options)
            all_min = values.min(1)
            order = sorted(
                np.flatnonzero((all_min > 0) & np.any(params != 0.0, axis=1)),
                key=lambda i: (
                    all_min[i] <= 21,
                    np.linalg.norm(params[i]) if all_min[i] > 21 else -all_min[i],
                    -all_min[i],
                ),
            )
            for i in order[:5]:
                ref = np.array([matrix_pose(M) for M in mats[i]])
                key = f"d{distance:g}_p{i:02d}"
                kind = "tilt_drag" if np.any(params[i, 1:]) else "spin"
                found = fixed_path(
                    solver,
                    robot,
                    scene,
                    row,
                    base,
                    key,
                    ref,
                    np.broadcast_to(params[i], (len(ref), 3)),
                    tool,
                )
                record(key, found, float(all_min[i]), kind)
                if found and all_min[i] > 22:
                    break
            if not any(r["target_node_min_mm"] > 21 for r in commands):
                margins = (21.0, 20.05, 1.0) if screen["minimum_mm"] <= 0 else (21.0, 20.05)
                for margin in margins:
                    key = f"joint_{margin:g}"
                    chosen, diagnostics = select_chain(
                        scene, robot, original, tool, main, base, mats, values, params, margin
                    )
                    if not chosen:
                        trials.append(dict(key=key, status="joint_search_failed", **diagnostics))
                        continue
                    cmd = refined_dense(chosen, original, tool, robot, main, scene, mats, params)
                    if cmd is None:
                        trials.append(dict(key=key, status="dense_refinement_failed", **diagnostics))
                        continue
                    best = min(values[k, j] for j, (_, k) in enumerate(chosen))
                    kind = "tilt_drag" if np.any(cmd["process_parameters"][:, 1:]) else "spin"
                    record(
                        (key),
                        (cmd, "joint process/rail analytical IK and continuity DP"),
                        float(best),
                        kind,
                    )
                    break
    write(
        p / "result.json",
        dict(
            task=task,
            distance_mm=distance,
            trials=trials,
            commands=commands,
            elapsed_s=time.perf_counter() - start,
        ),
    )
    print(task, distance, len(commands), len(trials), flush=True)


def main():
    global OUT
    parser = argparse.ArgumentParser()
    parser.add_argument("shard", type=int)
    parser.add_argument("count", type=int)
    parser.add_argument("--nominal", action="store_true")
    args = parser.parse_args()
    while not (OUT / "policy.json").exists():
        time.sleep(4)
    policy = read(STUDY / "policy.json")["primary"]
    if args.nominal:
        policy = dict.fromkeys(("0", "45", "75"), 80)
        OUT = STUDY / "nominal"
    entries = {x["task"]: x for x in read(V53 / "final_selection.json")["selected"]}
    rows = {r["task"]: r for r in population()}
    tasks = sorted(entries, key=important)[args.shard :: args.count]
    robot = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    solver = load_solver("assets/assumption_robot/robot.urdf", str(WEIGHTS))
    scene = ClearanceScene(solver.robot, load(ROOT / rows[tasks[0]]["target"])["T_C_B0"], 0.020)
    scene.state(robot.limits.mean(1))
    for t in tasks:
        name = entries[t]["config"].split("_")[-1]
        solve(t, rows[t], entries[t], policy[name], solver, robot, scene)
    write(OUT / f"plan_done_{args.shard}.json", dict(tasks=len(tasks), count=args.count))


if __name__ == "__main__":
    main()
