"""Automatic per-task planner using the existing CppFlow and recovery kernels."""
import argparse
from itertools import product
import time

import numpy as np
from jrl.utils import set_seed

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import pose_matrix
from industrial_cppflow.learning import load_solver
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.upstream_adapter import industrial_semantics, make_sampler
from v5_common import load, read, sha, write
from v51_cached_graph import search
from v52_local import setup_base
from v53_plan import dense_path, run as analytic
from v55_model import Process
from v55_plan import best_profile, joint_graph, make_dense, seed_flow
from v6_common import CLEARANCE, Target, URDF, WEIGHTS
from v6_e1 import fence, problem
from v6_e2 import refine
from v6_e3 import WholeGun
from v61_common import MODES, OUT, POLICY, configuration, request, task_dir, timed


class Gun(WholeGun):
    def set_pose(self, flange):
        pose = flange @ self.rig
        self.gun.setCurrentTransform(pose[:3, :3].T.ravel().tolist(), pose[:3, 3].tolist())

    def environment_near(self, flange, threshold):
        self.set_pose(flange)
        return any(self.gun.withinDistance(geom, float(threshold)) for geom in self.cars)

    def bind(self, target):
        setup_base(self.scene, target.base)
        reg = np.linalg.inv(target.tool) @ self.rig
        radius = np.linalg.norm(self.vertices @ reg[:3, :3].T + reg[:3, 3], axis=1).max()
        self.slack = .0001 + 2 * radius * np.sin(np.deg2rad(.1) / 2) + 1e-8
        flanges = [pose_matrix(pose) for pose in target.flange]
        self.clear_nominal = np.array([not self.environment_near(p, CLEARANCE + self.slack) for p in flanges])
        self.blocked_nominal = np.array([
            not gap and self.environment_near(p, CLEARANCE - self.slack)
            for gap, p in zip(self.clear_nominal, flanges)
        ])

    def point(self, q, j=None):
        if j is not None and self.blocked_nominal[j]:
            return "gun_pose_bound"
        arm_self, arm_env, _ = self.scene.state(q)
        if arm_self or arm_env:
            return "arm_self" if arm_self else "arm_environment"
        return self.gun_state(q, env=j is None or not self.clear_nominal[j])


def process_profiles(groups):
    profiles = []
    for margin, weight in ((23.5, 1.5), (21., 1.), (20.18, .5)):
        good = [layer[layer[:, 4] > margin] for layer in groups]
        if all(map(len, good)):
            profile, _ = best_profile(good, weight)
            if profile is not None and not any(np.allclose(profile[:, :4], a[:, :4]) for a in profiles):
                profiles.append(profile)
    return profiles


class Planner:
    def __init__(self, config, sample):
        self.config = config
        self.solver = load_solver(URDF, WEIGHTS)
        self.robot = self.solver.robot
        self.serial = SerialRobot(URDF)
        self.scene = ClearanceScene(self.robot, sample.base, CLEARANCE)
        self.gun = Gun(self.scene)

    def core(self, target, folder):
        timings = {}
        started = time.time()
        limits = target.configure(self.robot)
        with timed(timings, "fixed_tool_precheck"):
            self.gun.bind(target)
        with timed(timings, "ikflow"):
            set_seed(POLICY["seed"])
            k = POLICY["generated"]
            p = problem(target, self.robot)
            sampler = make_sampler(self.solver, k, 50.0)
            with industrial_semantics("kinematics_debug"):
                import torch
                latents = sampler._sample_latents(k, target.n)
                raw = torch.stack(sampler._get_k_ikflow_qpaths(p.target_path, latents, k)).cpu().numpy()
            fence()
        q0 = POLICY["initial"]
        with timed(timings, "bounded_tcp_lm"):
            q = refine(self.robot, target, raw[:q0], "bounded_tcp")
            pose = target.pose_eligible(q, self.robot, limits)
        missing = np.flatnonzero(self.gun.blocked_nominal).tolist()
        stages = []
        if missing:
            mask = np.zeros_like(pose)
            layers = []
            path = None
            ratio = None
        else:
            with timed(timings, "geometry_qualification"):
                mask, stats = self.gun.mask(q, pose)
            with timed(timings, "candidate_reselection"):
                layers, ratio, path = search(q, mask)
            stages.append(stats)
        if not missing and (ratio is None or ratio > 1.0):
            deadline = time.perf_counter() + POLICY["augment_seconds"]
            with timed(timings, "candidate_augmentation"):
                extra = refine(self.robot, target, raw[q0:], "bounded_tcp")
                eligible = target.pose_eligible(extra, self.robot, limits)
                ok, stats = self.gun.mask(extra, eligible, deadline)
                q = np.concatenate((q, extra))
                pose = np.concatenate((pose, eligible))
                mask = np.concatenate((mask, ok))
                if time.perf_counter() <= deadline:
                    layers, ratio, path = search(q, mask)
                stages.append(stats)
        pool = folder / "pool.npz"
        np.savez_compressed(pool, q=q, pose_eligible=pose, eligible=mask)
        result = None
        reason = "fixed_tool_bound_candidate" if missing else "no_continuous_candidate"
        if path is not None and ratio is not None and ratio <= 1.0:
            with timed(timings, "densification"):
                dense = dense_path(path.astype(float), target.tcp, target.tool, self.serial,
                                   limits, self.serial.joints[-1][2], self.scene)
            if dense is not None:
                cmd = dict(dense, joint_names=self.serial.names, T_F_TCP=target.tool, T_C_B0=target.base,
                           T_C_O=target.data["T_C_O"], source_target_sha256=target.row["target_sha256"])
                result = request(folder / "core", target, cmd, "core", "strict", timings.copy())
                reason = None
            else:
                reason = "dense_projection_failed"
        c = dict(timings=timings, start_epoch=started, pool_sha256=sha(pool), candidates=len(q),
                 layers=layers, graph_ratio=ratio, qualifications=stages, command=result, reason=reason,
                 bound_nodes=missing, tool_motion_slack_m=float(self.gun.slack))
        write(folder / "core.json", c)
        print("CORE", target.task, reason or "audit", len(q), round(sum(timings.values()), 3), flush=True)

    def solve_analytic(self, target, folder, core, attempt):
        data = load(folder / "pool.npz")
        assert sha(folder / "pool.npz") == core["pool_sha256"]
        data["sha256"] = core["pool_sha256"]
        setup_base(self.scene, target.base)
        target.configure(self.robot)
        layers = sorted(core["layers"], key=lambda x: (x["candidates"], abs(x["node"] - target.n // 2)))
        first = layers[0]["node"] if layers else target.n // 2
        # Each retry changes redundancy coverage, using only this run's samples.
        witness = first if attempt == 0 else (target.n // 2 if first != target.n // 2 else target.n // 4)
        key = "analytic_" + str(attempt)
        r = analytic(self.scene, self.serial, target.row, key, target.tool, "strict", root=folder,
                     pool=data, witness=witness, rail_count=(33, 65)[attempt])
        if r["geometry_precheck"]:
            f = folder / "plan" / key / target.task / "command.npz"
            assert sha(f) == r["command_sha256"]
            request(folder / key, target, load(f), "analytic", "strict", {"analytic_search": r["seconds"]})
        write(folder / (key + ".json"), r)
        print("ANALYTIC", target.task, attempt, r["geometry_precheck"], flush=True)

    def process(self, target, folder, mode, index, core):
        stage = folder / mode
        stage.mkdir(parents=True, exist_ok=True)
        timing = {}
        p = Process(target.task, target.data)
        assert np.array_equal(p.tool_180, target.tool)
        target.configure(self.robot)
        limits = self.serial.limits.copy()
        limits[0] = target.rail
        setup_base(self.scene, target.base)
        if mode == "catalog180":
            with timed(timing, "process_catalog"):
                profiles, groups = self.catalog(p, stage)
        else:
            with timed(timing, "process_profile_dp"):
                groups = [load(stage / ("layer_%04d.npz" % j))["candidates"] for j in range(target.n)]
                profiles = process_profiles(groups)
        diagnostics = []
        chosen = []
        rail_seeds = [np.empty(0) for _ in range(target.n)]
        nominal = load(folder / "pool.npz")
        assert sha(folder / "pool.npz") == core["pool_sha256"]
        # Fresh pointwise anchors only guide process/rail DP, never serve as a final path.
        idx = np.argmax(nominal["pose_eligible"], axis=0)
        anchors = nominal["q"][idx, np.arange(target.n)]
        for i, profile in enumerate(profiles[:5]):
            with timed(timing, "process_ikflow"):
                rail_seeds, coarse = seed_flow(p, target.row, profile, mode, str(i), self.scene,
                                               self.solver, self.serial, root=stage)
            with timed(timing, "process_projection"):
                cmd = make_dense(p, coarse, profile, self.serial, limits, self.scene) if coarse is not None else None
            if cmd is not None:
                chosen.append((cmd, profile, "process_flow"))
                # Keep multiple independently audited candidates in a continuous window.
                if mode == "catalog180" or len(chosen) >= 2:
                    break
        if not chosen and groups:
            for margin, weight in ((21., 1.), (20.05, .5)):
                good = [layer[layer[:, 4] > margin] for layer in groups]
                if not all(map(len, good)):
                    continue
                for reverse in (False, True):
                    with timed(timing, "process_analytic_dp"):
                        chain, diag = joint_graph(p, good, self.scene, self.serial, limits, anchors,
                                                  rail_seeds, reverse, weight)
                    diagnostics.append(diag)
                    if chain:
                        coarse, profile = map(np.asarray, zip(*chain))
                        with timed(timing, "process_projection"):
                            cmd = make_dense(p, coarse, profile, self.serial, limits, self.scene)
                        if cmd is not None:
                            chosen.append((cmd, profile, "process_analytic"))
                            break
                if chosen:
                    break
        jobs = []
        for k, (cmd, profile, source) in enumerate(chosen):
            cmd["source_target_sha256"] = target.row["target_sha256"]
            cmd["node_screen_clearance_mm"] = profile[:, 4]
            jobs.append(request(folder / f"adjusted_{index}_{k}", target, cmd, source, mode, timing.copy()))
        write(stage / "planned.json", dict(jobs=jobs, timings=timing, trials=diagnostics, profiles=len(profiles)))
        print("PROCESS PLAN", target.task, mode, len(jobs), flush=True)

    def catalog(self, p, stage):
        spins = (0, -15, 15, -30, 30, -60, 60, -90, 90, -120, 120, -150, 150, 180)
        tilts = [(0, 0), (-5, 0), (5, 0), (0, -5), (0, 5), (-10, 0), (10, 0), (0, -10), (0, 10)]
        tuples = sorted(product(spins, tilts), key=lambda x: (x[1] != (0, 0), np.linalg.norm(x[1]), abs(x[0])))
        layers = [[] for _ in p.reference]
        profiles = []
        for spin, (tilt, drag) in tuples:
            x = np.array([180., spin, tilt, drag])
            values = []
            for j in range(len(p.reference)):
                flange = p.flange(j, x)
                gap = 0.0
                for threshold in (.025, .022, .02005):
                    if not self.gun.environment_near(flange, threshold):
                        gap = threshold * 1000.0
                        break
                v = np.r_[x, gap, 0., 0., 0., 0.]
                values.append(v)
                if gap > 20:
                    layers[j].append(v)
            if min(x[4] for x in values) > 20:
                profiles.append(np.array(values))
                if len(profiles) >= 7:
                    break
        groups = [np.asarray(x).reshape(-1, 9) for x in layers]
        np.savez_compressed(stage / "catalog_counts.npz", eligible=np.array([len(x) for x in groups]))
        return sorted(profiles, key=lambda r: (r[:, 4].min() < 22., np.linalg.norm(r[0, 1:4]))), groups

    def advance(self, target, folder):
        c = read(folder / "core.json")
        for key in ("core", "analytic_0", "analytic_1"):
            a = folder / key
            f = a / "request.json"
            if f.exists():
                if not (a / "audit.json").exists():
                    return False
                answer = read(a / "audit.json")
                if answer["passed"]:
                    return finish(folder, c, read(f), answer)
        safe_to_adjust = False
        if c["bound_nodes"]:
            f = folder / "bound_request.json"
            if not f.exists():
                write(f, dict(task=target.task, nodes=c["bound_nodes"], slack_m=c["tool_motion_slack_m"],
                              submitted_at=time.time()))
            ack = folder / "bound.json"
            if not ack.exists():
                return False
            safe_to_adjust = bool(read(ack)["proven"])
        if not safe_to_adjust:
            for attempt in range(2):
                key = "analytic_" + str(attempt)
                if not (folder / (key + ".json")).exists():
                    self.solve_analytic(target, folder, c, attempt)
                    return False
            safe_to_adjust = any(read(a).get("gun_rejected", False) for a in folder.glob("*/audit.json"))
        if not safe_to_adjust:
            return finish(folder, c, reason="strict_search_exhausted")
        for index, mode in enumerate(MODES):
            stage = folder / mode
            f = stage / "planned.json"
            if not f.exists():
                if mode != "catalog180" and not (stage / "ready.json").exists():
                    if not (stage / "search_request.json").exists():
                        write(stage / "search_request.json", dict(task=target.task, mode=mode, started=time.time()))
                    return False
                self.process(target, folder, mode, index, c)
                return False
            for job in read(f)["jobs"]:
                audit = folder / job["key"] / "audit.json"
                if not audit.exists():
                    return False
                answer = read(audit)
                if answer["passed"]:
                    return finish(folder, c, job, answer)
        variable = folder / "variable" / "planned.json"
        if variable.exists() and not read(variable)["jobs"]:
            pending_repair = any(
                not read(folder / mode / "planned.json")["jobs"]
                and not (folder / mode / "profile_repair.json").exists()
                for mode in ("catalog180", "fixed180", "variable")
            )
            if pending_repair:
                return False
        return finish(folder, c, reason="process_windows_exhausted")


def finish(folder, core, cmd=None, audit=None, reason=None):
    write(folder / "selection.json", dict(task=folder.name, started_at=core["start_epoch"], selected_at=time.time(),
          selected=cmd, audit=audit, failure=reason))
    print("DECISION", folder.name, cmd["source"] if cmd else reason, flush=True)
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--shard", type=int, required=True)
    parser.add_argument("--shards", type=int, required=True)
    args = parser.parse_args()
    config = configuration()
    rows = config["tasks"][args.shard::args.shards]
    if not rows:
        return
    targets = [Target(row, config["tools"]) for row in rows]
    if all((task_dir(t.task) / "selection.json").exists() for t in targets):
        return
    planner = Planner(config, targets[0])
    for target in targets:
        folder = task_dir(target.task)
        folder.mkdir(parents=True, exist_ok=True)
        if not (folder / "core.json").exists():
            planner.core(target, folder)
        if not (folder / "selection.json").exists():
            planner.advance(target, folder)
    while True:
        pending = [t for t in targets if not (task_dir(t.task) / "selection.json").exists()]
        if not pending:
            break
        for t in pending:
            planner.advance(t, task_dir(t.task))
        time.sleep(2)
    write(OUT / ("planner_%d.json" % args.shard), dict(tasks=len(rows)))


if __name__ == "__main__":
    main()
