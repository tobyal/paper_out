"""Evaluate a fixed tool transform on complete windows. Exact-IK supplement with cached redundancy seeds."""

import argparse
import csv
import time

import numpy as np
from v5_common import ROOT, initial, load, population, read, sha, write
from v51_cached_graph import SCALE, search
from v51_rail_probe import solutions
from v52_local import setup_base

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import angular_distance, pose_matrix, slerp, tool_poses
from industrial_cppflow.robot import SerialRobot, jrl_robot

OUT = ROOT / "results/v53"


def closest(qs, anchor, lim):
    if not len(qs):
        return None
    qs = qs.copy()
    for i in [4, 6]:
        v = qs[:, i] + 2 * np.pi * np.rint((anchor[i] - qs[:, i]) / (2 * np.pi))
        ok = (v >= lim[i, 0]) & (v <= lim[i, 1])
        qs[ok, i] = v[ok]
    return qs[np.argmin(np.max(abs(qs - anchor) / SCALE, axis=1))]


def dense_path(path, ref, tool, robot, limits, fixed, scene):
    off = np.linalg.inv(tool) @ np.linalg.inv(fixed)
    for factor in [1, 2, 4]:
        Q = [path[0]]
        refs = [ref[0]]
        nodes = [0]
        mapping = [[0, 0.0]]
        for i, (a, b) in enumerate(zip(path, path[1:])):
            n = (
                max(1, int(np.ceil(np.max(np.abs(b - a) / np.r_[0.0018, np.repeat(np.deg2rad(0.45), 6)]))))
                * factor
            )
            for h in range(1, n + 1):
                u = h / n
                s = a * (1 - u) + b * u
                tcp = np.r_[ref[i, :3] * (1 - u) + ref[i + 1, :3] * u, slerp(ref[i, 3:], ref[i + 1, 3:], u)]
                if h < n:
                    s = closest(solutions(pose_matrix(tcp) @ off, [s[0]], limits), s, limits)
                if s is None:
                    return None
                Q.append(s)
                refs.append(tcp)
                mapping.append([i, u])
            nodes.append(len(Q) - 1)
        Q = np.array(Q)
        refs = np.array(refs)
        fk = robot.fk(Q)
        actual = tool_poses(fk, tool)
        if not np.all(abs(np.diff(Q, axis=0)) <= np.r_[0.002, np.repeat(np.deg2rad(0.5), 6)]):
            continue
        if not (
            np.all((Q >= limits[:, 0]) & (Q <= limits[:, 1]))
            and np.max(np.linalg.norm(refs[:, :3] - actual[:, :3], axis=1)) <= 0.0001
            and np.max(np.rad2deg(angular_distance(refs[:, 3:], actual[:, 3:]))) <= 0.1
        ):
            return None
        return dict(q=Q, poses=fk, nominal_tcp_target=refs, node_indices=nodes, sample_mapping=mapping)
    return None


def run(scene, robot, row, key, tool, mode, root=OUT, *, pool=None, witness=None,
        rail_count=33, trace_stage=None):
    task = row["task"]
    folder = root / "plan" / key / task
    dest = folder / "result.json"
    if dest.exists():
        return read(dest)
    folder.mkdir(parents=True, exist_ok=True)
    d = load(ROOT / row["target"])
    assert sha(ROOT / row["target"]) == row["target_sha256"]
    ref = tool_poses(d["target"], d["T_F_TCP"])
    fixed = robot.joints[-1][2]
    off = np.linalg.inv(tool) @ np.linalg.inv(fixed)
    frames = [pose_matrix(r) @ off for r in ref]
    N = len(ref)
    lim = robot.limits.copy()
    lim[0] = d["rail_limits_m"]
    setup_base(scene, d["T_C_B0"])
    start = time.monotonic()
    if pool is None:
        b = initial(row)
        pool = load(ROOT / b["pool"])
        pool_hash = b["pool_sha256"]
        w = ROOT / "results/v51/wrist" / (task + ".json")
        g = ROOT / "results/v51/gap_distance" / (task + ".json")
        j = N // 2
        if w.exists():
            j = min(read(w)["nodes"], key=lambda z: z["link6_upper_mm"])["node"]
        if g.exists():
            j = int(read(g)["node"])
    else:
        pool_hash = pool["sha256"]
        j = N // 2 if witness is None else witness
    q = pool["q"]
    valid = pool["pose_eligible"]
    v = q[valid[:, j], j, 0]
    rails = np.unique(
        np.clip(
            np.r_[
                d["external_axis_m"][j],
                np.linspace(*lim[0], rail_count),
                np.quantile(v, np.linspace(0, 1, 21)) if len(v) else [],
            ],
            *lim[0],
        )
    )
    states = solutions(frames[j], rails, lim)
    anchors = []
    nchecks = 0
    reject = {}
    examples = {}

    def clear(s, details=False):
        nonlocal nchecks
        a, b, detail = scene.state(s, details=details)
        nchecks += 1
        if a or b:
            if details:
                pairs = detail["environment_pairs"]
                for link, kind, c in pairs:
                    label = f"{link}/{kind}/{c}"
                    reject[label] = reject.get(label, 0) + 1
            return False
        return True

    for s in states:
        if clear(s, True):
            anchors.append(s)

    def try_chain(P):
        if np.max(abs(np.diff(P, axis=0)) / SCALE) > 1:
            return False
        if trace_stage:
            from v62_timing import Span
            with Span(task, trace_stage, "densification", attempt=key, nodes=len(P)) as e:
                x = dense_path(P, ref, tool, robot, lim, fixed, scene)
                e.result(x is not None, states=len(x["q"]) if x is not None else 0)
        else:
            x = dense_path(P, ref, tool, robot, lim, fixed, scene)
        if x is None:
            return False
        for label, Q in [("coarse", P), ("dense", x["q"])]:
            a = scene.verify_path(Q)
            if not a["passed"]:
                examples[label] = a["failure"]
                return False
        np.savez_compressed(
            folder / "command.npz",
            **x,
            joint_names=robot.names,
            T_F_TCP=tool,
            T_C_B0=d["T_C_B0"],
            T_C_O=d["T_C_O"],
            source_target_sha256=row["target_sha256"],
        )
        return True

    solved = False
    method = None
    envelope = set()
    best_span = 0
    if anchors:
        # Start at the recorded rail, then use farthest-point branch diversity.
        left = list(anchors)
        chosen = [left.pop(int(np.argmin([abs(s[0] - d["external_axis_m"][j]) for s in left])))]
        while left and len(chosen) < 16:
            idx = np.argmax(
                [min(np.linalg.norm((s - a) / np.r_[0.3, np.ones(6)]) for a in chosen) for s in left]
            )
            chosen.append(left.pop(idx))
        for seed in chosen:
            chain = {j: seed}
            for sign in [-1, 1]:
                prev = seed
                for i in range(j + sign, N if sign == 1 else -1, sign):
                    found = None
                    for delta in [0, -0.009, 0.009, -0.018, 0.018]:
                        rail = np.clip(prev[0] + delta, *lim[0])
                        s = closest(solutions(frames[i], [rail], lim), prev, lim)
                        if s is not None and np.max(abs(s - prev) / SCALE) <= 1 and clear(s):
                            found = s
                            break
                    if found is None:
                        break
                    chain[i] = prev = found
            envelope.update(chain)
            best_span = max(best_span, len(chain))
            if len(chain) == N and try_chain(np.array([chain[i] for i in range(N)])):
                solved = True
                method = "cached-rail analytic branch continuation"
                break
        if not solved:
            # Full layered physical minimax DP. Preserve every admissible grid branch.
            layers = {}
            for i in sorted(range(N), key=lambda i: abs(i - j)):
                candidates = solutions(frames[i], rails, lim)
                ok = [s for s in candidates if clear(s)]
                if not ok:
                    examples["empty_dp_layer"] = i
                    break
                layers[i] = np.array(ok)
            if len(layers) == N:
                k = max(map(len, layers.values()))
                Q = np.zeros((k, N, 7))
                M = np.zeros((k, N), bool)
                for i, vv in layers.items():
                    Q[: len(vv), i] = vv
                    M[: len(vv), i] = True
                _, ratio, path = search(Q, M)
                examples["dp_ratio"] = ratio
                if ratio is not None and ratio <= 1 and try_chain(path):
                    solved = True
                    method = "cached-rail analytic candidates and union DP"
    np.savez_compressed(folder / "witness.npz", q=np.asarray(anchors).reshape(-1, 7), rail=rails)
    result = dict(
        task=task,
        config=key,
        task_sha256=row["target_sha256"],
        pool_sha256=pool_hash,
        nodes=N,
        witness=j,
        anchor_candidates=len(states),
        anchor_valid=len(anchors),
        anchor_rejections=reject,
        connected_nodes=best_span,
        diagnostic=examples,
        geometry_precheck=solved,
        method=method,
        seconds=time.monotonic() - start,
        queries=nchecks,
        command_sha256=sha(folder / "command.npz") if solved else None,
    )
    write(dest, result)
    print(key, task, solved, len(anchors), best_span, N, round(result["seconds"], 2), flush=True)
    return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--tool", required=True)
    a = p.parse_args()
    name = a.tool
    des = read(OUT / "design.json")
    pilot = des["pilot"][name]
    C = {k: np.array(v) for k, v in des["configurations"].items()}
    rows = {r["task"]: r for r in population()}
    meta = list(csv.DictReader((ROOT / "results/aggregate/v52/tool_mapping.csv").open()))
    tasks = [r["task"] for r in meta if r["tool"].split("_")[1] == name]
    prior = {
        r["task"]: r["whole_path_passed"] == "True"
        for r in csv.DictReader((ROOT / "results/aggregate/v52/whole_path_status.csv").open())
    }
    model = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    robot = jrl_robot(ROOT / "assets/assumption_robot/robot.urdf")
    scene = ClearanceScene(robot, load(ROOT / rows[pilot[0]]["target"])["T_C_B0"], 0.020)
    rank = OUT / ("rank_" + name + ".json")
    while not rank.exists():
        time.sleep(2)
    keys = []
    for r in read(rank):
        k = r["key"]
        if k in ["base", "end"] or any(np.linalg.norm(C[k] - C[prev]) < 0.05 for prev in keys):
            continue
        keys.append(k)
        if len(keys) == 4:
            break
    scores = []
    for k in keys:
        results = [run(scene, model, rows[t], k, C[k], "pilot") for t in pilot]
        gain = sum(x["geometry_precheck"] and not prior[x["task"]] for x in results)
        loss = sum(not x["geometry_precheck"] and prior[x["task"]] for x in results)
        scores.append(dict(key=k, gain=gain, loss=loss))
    best = min(scores, key=lambda x: (x["loss"] - x["gain"], x["loss"], -x["gain"]))
    # Evaluate the strongest alternative on every exposed task even if the pilot tied.
    k = best["key"]
    write(OUT / ("selection_" + name + ".json"), dict(tool=name, key=k, pilot=scores))
    for t in tasks:
        run(scene, model, rows[t], k, C[k], "full")
    write(OUT / ("planned_" + name + ".json"), dict(tasks=tasks, key=k))


if __name__ == "__main__":
    main()
