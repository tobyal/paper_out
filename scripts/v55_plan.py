"""Joint process/rail path search, with exact reference-aware interpolation."""

import argparse
import time

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, read, sha, write
from v51_rail_probe import solutions
from v52_local import setup_base
from v53_plan import SCALE, closest
from v55_model import HARD, OUT, V54, Process, rotation_distance, row_data

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import (
    angular_distance,
    matrix_pose,
    normalize,
    pose_matrix,
    slerp,
    tool_poses,
)
from industrial_cppflow.robot import SerialRobot

MODES = ("fixed180", "variable", "tilt15", "tilt20")
PARAM_STEP = np.array([10.0, 8.0, 3.5, 3.5])


def process_delta(x, y):
    delta = np.asarray(x) - np.asarray(y)
    delta[..., 1] = rotation_distance(x[..., 1], y[..., 1])
    return delta


def local_cost(group, clearance_bias):
    return (
        0.9 * group[:, 5]
        + 0.004 * np.linalg.norm(group[:, 2:4], axis=1)
        + 0.0004 * np.abs(group[:, 1])
        - 0.02 * clearance_bias * group[:, 4]
    )


def layer_groups(t, mode):
    return [
        load(f)["candidates"] for f in sorted((OUT / "enriched_bounded" / mode / t).glob("[0-9][0-9].npz"))
    ]


def best_profile(groups, weight):
    scores = []
    parents = []
    for j, layer in enumerate(groups):
        cost = local_cost(layer, weight)
        if j == 0:
            scores.append(cost)
            parents.append(None)
            continue
        delta = process_delta(layer[:, None, :4], groups[j - 1][None, :, :4]) / PARAM_STEP
        scaled = np.max(abs(delta), axis=2)
        total = np.where(
            scaled <= 1.0 + 1e-8, scores[-1][None, :] + 0.4 * np.linalg.norm(delta, axis=2), np.inf
        )
        scores.append(cost + total.min(1))
        parents.append(total.argmin(1))
        if not np.isfinite(scores[-1]).any():
            return None, j
    ix = int(scores[-1].argmin())
    ans = [groups[-1][ix]]
    for j in range(len(groups) - 1, 0, -1):
        ix = int(parents[j][ix])
        ans.append(groups[j - 1][ix])
    return np.asarray(ans[::-1]), None


def sampled_goal(p, j, u, a, b):
    x = (a + process_delta(b, a) * u)[:4]
    ref = p.reference
    exact = np.r_[(1 - u) * ref[j, :3] + u * ref[j + 1, :3], slerp(ref[j, 3:], ref[j + 1, 3:], u)]
    F = pose_matrix(exact)
    axis = F[:3, 2]
    tangent = (1 - u) * p.tangent[j] + u * p.tangent[j + 1]
    tangent = tangent - axis * (tangent @ axis)
    tangent = F[:3, 0] if np.linalg.norm(tangent) < 1e-9 else normalize(tangent)
    cross = np.cross(axis, tangent)
    effect = Rotation.from_rotvec(np.deg2rad(x[2] * tangent + x[3] * cross)).as_matrix()
    spin = Rotation.from_rotvec(np.deg2rad([0.0, 0.0, x[1]])).as_matrix()
    F[:3, :3] = effect @ F[:3, :3] @ spin
    return x, exact, F


def tool_poses_variable(flange, tool, distances):
    out = tool_poses(flange, tool)
    q = out[:, [4, 5, 6, 3]]
    out[:, :3] += Rotation.from_quat(q).as_matrix()[:, :, 2] * ((distances - 180.0) * 0.001)[:, None]
    return out


def make_dense(p, coarse, params, robot, limits, scene):
    inv_fixed = np.linalg.inv(robot.joints[-1][2])
    for factor in (1, 2, 4):
        states = [coarse[0]]
        chosen = [params[0, :4]]
        original = [p.reference[0]]
        goals = [matrix_pose(p.reference_frame(0, params[0, :4]))]
        nodes = [0]
        mapping = [[0, 0.0]]
        for j, (a, b) in enumerate(zip(coarse, coarse[1:])):
            count = (
                max(1, int(np.ceil(np.max(abs(b - a) / np.r_[0.0018, np.repeat(np.deg2rad(0.45), 6)]))))
                * factor
            )
            for h in range(1, count + 1):
                u = h / count
                pars, ref, F = sampled_goal(p, j, u, params[j, :4], params[j + 1, :4])
                initial = a * (1 - u) + b * u
                target = F @ np.linalg.inv(p.matrix(pars[0])) @ inv_fixed
                q = b if h == count else closest(solutions(target, [initial[0]], limits), initial, limits)
                if q is None:
                    return None
                states.append(q)
                chosen.append(pars)
                original.append(ref)
                goals.append(matrix_pose(F))
                mapping.append([j, u])
            nodes.append(len(states) - 1)
        states = np.array(states)
        goals = np.array(goals)
        chosen = np.array(chosen)
        if np.any(
            np.max(abs(np.diff(states, axis=0)), axis=0) > np.r_[0.002, np.repeat(np.deg2rad(0.5), 6)]
        ):
            continue
        if np.any((states < limits[:, 0]) | (states > limits[:, 1])):
            return None
        poses = robot.fk(states)
        tcp = tool_poses_variable(poses, p.tool_180, chosen[:, 0])
        if (
            np.max(np.linalg.norm(tcp[:, :3] - goals[:, :3], axis=1)) > 1e-5
            or np.rad2deg(angular_distance(tcp[:, 3:], goals[:, 3:])).max() > 0.01
        ):
            return None
        if not (scene.verify_path(coarse)["passed"] and scene.verify_path(states)["passed"]):
            return None
        return dict(
            q=states,
            poses=poses,
            nominal_tcp_target=goals,
            original_tcp_target=np.array(original),
            process_parameters=chosen,
            distance_mm=chosen[:, 0],
            sample_mapping=np.asarray(mapping),
            node_indices=np.asarray(nodes),
            T_F_TCP=p.tool_180,
            T_C_B0=p.base,
            T_C_O=p.data["T_C_O"],
            joint_names=robot.names,
        )
    return None


def seed_flow(p, row, profile, mode, tag, scene, solver, robot, root=OUT, *, trace_stage=None):
    from v53_cad_plan import flow

    # The fixed 180 mm representation preserves each desired flange pose.
    # We solve the actual distance-varying TCP reference independently below.
    key = f"{mode}_{tag}"
    d = dict(
        p.data,
        target=np.array([p.virtual_reference(j, x[:4]) for j, x in enumerate(profile)]),
        T_F_TCP=np.eye(4),
    )
    derived = root / "flow_targets" / key / (p.task + ".npz")
    derived.parent.mkdir(parents=True, exist_ok=True)
    if not derived.exists():
        np.savez_compressed(derived, **d)
    new = dict(row, target=derived.relative_to(ROOT).as_posix(), target_sha256=sha(derived))
    run = flow(solver, robot, scene, new, key, p.tool_180, root=root / "flow",
               trace_stage=trace_stage, trace_mode=mode)
    folder = root / "flow/plan" / key / p.task
    pool = load(folder / "flow.npz")
    rails = []
    for j in range(len(profile)):
        rs = pool["q"][pool["eligible"][:, j], j, 0]
        rails.append(np.quantile(rs, np.linspace(0, 1, 9)) if len(rs) else np.empty(0))
    if run["geometry_precheck"]:
        x = load(folder / "command.npz")
        return rails, x["q"][x["node_indices"]]
    return rails, None


def bounded_branch(q, anchors, limits):
    q = q.copy()
    for col in (4, 6):
        next_angle = q[col] + 2 * np.pi * np.rint((anchors[col] - q[col]) / (2 * np.pi))
        if limits[col, 0] <= next_angle <= limits[col, 1]:
            q[col] = next_angle
    return q


def joint_graph(p, groups, scene, robot, limits, anchors, rail_seeds, reverse, weight):
    inv_fixed = np.linalg.inv(robot.joints[-1][2])
    layers = []
    clock = time.monotonic()
    indices = list(range(len(groups)))
    if reverse:
        indices.reverse()
    visited = 0
    for j in indices:
        anchor = anchors[j]
        layer = groups[j]
        local = local_cost(layer, weight)
        order = np.argsort(local)[:23]
        layer = layer[order]
        local = local[order]
        visiting = []
        for u, (opts, cost) in enumerate(zip(layer, local)):
            x = opts[:4]
            frame = p.flange(j, x) @ inv_fixed
            parent_q = []
            parent_ids = []
            parent_cost = []
            if layers:
                layer_before = layers[-1]
                possible = [
                    i
                    for i, (qx, xx, c, _) in enumerate(layer_before)
                    if np.max(abs(process_delta(x, xx[:4]) / PARAM_STEP)) <= 1.0 + 1e-8
                ]
                if not possible:
                    continue
                chosen = sorted(possible, key=lambda i: layer_before[i][2])[:28]
                parent_q = np.array([layer_before[i][0] for i in chosen])
                parent_cost = np.array([layer_before[i][2] for i in chosen])
                parent_ids = np.array(chosen)
                seeds = np.r_[
                    (parent_q[:, 0, None] + np.array([[0.0, -0.009, 0.009]])).ravel(), rail_seeds[j]
                ]
            else:
                seeds = np.r_[np.linspace(*limits[0], 35), rail_seeds[j]]
            rails = np.unique(
                np.clip(
                    np.r_[
                        seeds,
                        anchor[0] + np.array([0.0, -0.009, 0.009, -0.035, 0.035, -0.10, 0.10]),
                        p.data["external_axis_m"][j],
                    ],
                    *limits[0],
                )
            )
            solutions_j = solutions(frame, rails, limits)
            for q0 in solutions_j:
                if time.monotonic() - clock > 110:
                    return None, dict(reason="joint_budget", node=j, checked=visited, reverse=reverse)
                if len(parent_q):
                    distances = []
                    adjusted = []
                    for q in parent_q:
                        s = bounded_branch(q0, q, limits)
                        distances.append(np.max(abs(s - q) / SCALE))
                        adjusted.append(s)
                    edges = np.where(
                        np.array(distances) <= 1.0, parent_cost + 0.35 * np.square(distances), np.inf
                    )
                    k = int(edges.argmin())
                    if not np.isfinite(edges[k]):
                        continue
                    q = adjusted[k]
                    prev = int(parent_ids[k])
                    score = edges[k] + cost
                else:
                    q = bounded_branch(q0, anchor, limits)
                    prev = -1
                    score = cost
                visiting.append(
                    (q, opts, float(score + 0.025 * np.linalg.norm((q - anchor) / SCALE)), prev)
                )
        visiting.sort(key=lambda a: a[2])
        retained = []
        fingerprints = set()
        for node in visiting:
            q, opts, _, _ = node
            key = tuple(
                np.round(np.r_[q / np.r_[0.012, np.repeat(0.10, 6)], opts[:4] / [4.0, 5.0, 1.5, 1.5]])
            )
            if key in fingerprints:
                continue
            collision, environment, _ = scene.state(q)
            visited += 1
            if collision or environment:
                continue
            retained.append(node)
            fingerprints.add(key)
            if len(retained) == 60:
                break
        if not retained:
            return None, dict(
                reason="no_joint_bridge", node=j, checked=visited, reverse=reverse, candidates=len(visiting)
            )
        layers.append(retained)
    ptr = 0
    path = []
    for layer in layers[::-1]:
        q, x, _, ptr = layer[ptr]
        path.append((q, x))
    if not reverse:
        path.reverse()
    return path, dict(reason="", checked=visited, layer_sizes=[len(a) for a in layers], reverse=reverse)


def main():
    from v53_cad_plan import WEIGHTS, load_solver

    parser = argparse.ArgumentParser()
    parser.add_argument("task", choices=HARD)
    a = parser.parse_args()
    t = a.task
    row, d = row_data(t)
    p = Process(t, d)
    previous = read(V54 / "selections.json")["expanded_process"][t]
    old = load(ROOT / previous["command"])
    anchors = old["q"][old["node_indices"]]
    assert len(anchors) == len(p.reference)
    robot = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    limits = robot.limits.copy()
    limits[0] = d["rail_limits_m"]
    solver = load_solver("assets/assumption_robot/robot.urdf", str(WEIGHTS))
    scene = ClearanceScene(solver.robot, d["T_C_B0"], 0.020)
    setup_base(scene, d["T_C_B0"])
    scene.state(anchors[0])
    for mode in MODES:
        folder = OUT / "planning" / t / mode
        done = folder / "result.json"
        if done.exists():
            continue
        while not (OUT / "enriched_bounded" / mode / t / "result.json").exists():
            time.sleep(3.0)
        groups0 = layer_groups(t, mode)
        assert len(groups0) == len(p.reference)
        folder.mkdir(parents=True, exist_ok=True)
        history = []
        cmds = []
        seen = []
        for margin, weight in [(23.5, 1.5), (21.0, 1.0), (20.18, 0.5), (0.4, 0.5)]:
            groups = [g[g[:, 4] > margin] for g in groups0]
            gaps = [j for j, g in enumerate(groups) if not len(g)]
            diag = dict(margin_mm=margin, empty_nodes=gaps)
            history.append(diag)
            if gaps:
                continue
            if margin < 20.0 and cmds:
                continue
            profile, gap = best_profile(groups, weight)
            diag["process_graph_gap"] = gap
            rails = [np.empty(0) for _ in groups]
            already = profile is not None and any(
                np.max(abs(process_delta(profile[:, :4], s))) < 1e-8 for s in seen
            )
            if already:
                continue
            if profile is not None:
                seen.append(profile[:, :4])
                rails, coarse = seed_flow(p, row, profile, mode, str(margin), scene, solver, robot)
            else:
                coarse = None
            candidate = make_dense(p, coarse, profile, robot, limits, scene) if coarse is not None else None
            method = "IKFlow K64, TCP refinement, physical DP, exact distance-aware projection"
            if candidate is None:
                diag["joint"] = []
                for reverse in (False, True):
                    chain, info = joint_graph(
                        p, groups, scene, robot, limits, anchors, rails, reverse, weight
                    )
                    diag["joint"].append(info)
                    if chain:
                        coarse = np.array([q for q, _ in chain])
                        profile = np.array([x for _, x in chain])
                        candidate = make_dense(p, coarse, profile, robot, limits, scene)
                    if candidate is not None:
                        break
                method = "adaptive analytic branches and process/rail DP"
            if candidate is None:
                continue
            key = mode + "_" + str(margin).replace(".", "p")
            path = folder / (key + ".npz")
            x = dict(
                candidate,
                source_target_sha256=row["target_sha256"],
                ray_risk_nodes=profile[:, 5:],
                node_screen_clearance_mm=profile[:, 4],
            )
            np.savez_compressed(path, **x)
            cmds.append(
                dict(
                    task=t,
                    mode=mode,
                    key=key,
                    method=method,
                    margin=margin,
                    command=path.relative_to(ROOT).as_posix(),
                    sha256=sha(path),
                    expected_min_mm=float(profile[:, 4].min()),
                    states=len(x["q"]),
                )
            )
            write(folder / "available.json", dict(commands=cmds))
            # Avoid expensive replicas of the same passes.
            if margin >= 21.0:
                break
        write(done, dict(mode=mode, task=t, commands=cmds, trials=history))
        print(t, mode, len(cmds), history, flush=True)
    write(OUT / "planning" / t / "done.json", dict(task=t))


if __name__ == "__main__":
    main()
