"""Recover the missing pre-LM Uniform errors. Time a replay, never replace V3 results."""
import hashlib
import os
import time
import numpy as np
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed

from industrial_cppflow.evaluation import candidate_pose_errors
from industrial_cppflow.learning import load_solver, refine_pose
from industrial_cppflow.quaternion_checks import vectorized_quaternion_checks
from sec43_experiment import OLD, OUT, URDF, INIT, KS, read, write, check


def timer():
    torch.cuda.synchronize()
    return time.perf_counter()


def run():
    cfg = check()
    control = {r["K"]: r for r in read(OLD / "metrics.json")["results"] if r["method"] == "uniform_pose_LM"}
    set_seed(cfg["seed"])
    solver = load_solver(URDF, INIT)
    robot = solver.robot
    limits = np.asarray(robot.actuated_joints_limits)
    target = np.load(cfg["test_data"])["y_test"][:cfg["count"]]
    folder = OUT / "uniform_timing"
    folder.mkdir(exist_ok=True)
    assert not (folder / "replay.json").exists()
    chunk = cfg["refinement_batch_size"]

    def clamp(q, *args, **kwargs):
        lim = torch.as_tensor(limits, device=q.device, dtype=q.dtype)
        return q.clamp(lim[:, 0] + cfg["clamp_inset"], lim[:, 1] - cfg["clamp_inset"])

    robot.clamp_to_joint_limits = clamp
    solver.generate_ik_solutions(torch.as_tensor(target[:10], device=DEVICE))
    rows = []
    for k in KS:
        ref = np.repeat(target, k, axis=0)
        t = torch.as_tensor(ref, device=DEVICE)
        # Advance the RNG just as in evaluate_ikflow. The conditional network is seed 0.
        with torch.inference_mode():
            for i in range(0, len(t), 2048):
                solver.generate_ik_solutions(t[i:i+2048], clamp_to_joint_limits=False)
        if k == 1:
            # Warm start pose LM, as Uniform follows Flow LM in the frozen run.
            with torch.random.fork_rng():
                refine_pose(robot, torch.zeros((10, robot.ndof), device=DEVICE), t[:10], cfg["steps"])
        t0 = timer()
        u = torch.rand((len(t), robot.ndof), device=DEVICE)
        lim = torch.as_tensor(limits, device=DEVICE, dtype=u.dtype)
        u = lim[:, 0] + u * (lim[:, 1] - lim[:, 0])
        generation = timer() - t0
        raw = u.cpu().numpy()
        h = hashlib.sha256(raw.tobytes()).hexdigest()
        assert h == control[k]["initial_seed_sha256"]
        t0 = timer()
        result = torch.cat([refine_pose(robot, u[i:i+chunk], t[i:i+chunk], cfg["steps"])
                            for i in range(0, len(t), chunk)])
        refinement = timer() - t0
        archived = np.load(OLD / f"uniform_pose_LM_K{k}.npz")["q"]
        replay = result.cpu().numpy()
        fk, pos, rot, finite = candidate_pose_errors(robot, raw, ref)
        valid = finite & (pos <= .1) & (rot <= .1) & ((raw >= limits[:, 0]) & (raw <= limits[:, 1])).all(1)
        np.savez_compressed(folder / f"uniform_raw_K{k}.npz", q=raw, target=target, fk=fk,
                            pos_err_mm=pos, rot_err_deg=rot, valid=valid)
        row = dict(K=k, initial_seed_sha256=h, generation_s=generation, refinement_s=refinement,
                   post_identical=bool(np.array_equal(replay, archived)),
                   post_max_abs_delta=float(np.abs(replay - archived).max()),
                   device=os.environ["CUDA_VISIBLE_DEVICES"], gpu=torch.cuda.get_device_name())
        print(row, flush=True)
        rows.append(row)
    write(folder / "replay.json", rows)


if __name__ == "__main__":
    with vectorized_quaternion_checks():
        run()
