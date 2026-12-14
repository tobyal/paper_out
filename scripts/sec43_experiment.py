"""Reproduce Section 4.3 without writing any V3/V6 file. Run from the project root."""
import argparse
import hashlib
import os
import pickle
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np

from v5_common import ROOT, read, write, sha
from v6_common import URDF, WEIGHTS, Target, task_population, specification

OUT = ROOT / "results/sec43_ikflow"
PUBLIC = ROOT / "results/aggregate/sec43_ikflow"
INIT = OUT / "seed0_init"
OLD = ROOT / "results/v3/fresh_evaluation_fast/v2_20k"
FK = OUT / "fk"
V6 = ROOT / "results/v6"
KS = [1, 10, 175]


def check():
    assert Path.cwd() == ROOT
    cfg = read(OLD / "config.json")
    w = read(WEIGHTS / "weights_manifest.json")
    train = read(WEIGHTS / "manifest.json")
    assert train["seed"] == 0 and train["samples"] == 100000
    assert train["network"] == w["network"] and train["identity_hash"] == w["identity_hash"]
    assert cfg["weights_sha256"] == sha(WEIGHTS / "best_weights.pkl") == w["weights_sha256"]
    assert cfg["training_dataset_sha256"] == sha(WEIGHTS / "dataset.npz") == w["dataset_sha256"]
    assert cfg["dataset_sha256"] == sha(Path(cfg["test_data"])) == "ec61e78dd73308f6b66076933be2b9f1f735b382a1dfeb357f0153cd4d117a17"
    assert sha(URDF) == cfg["urdf_sha256"] == w["urdf_sha256"]
    assert [cfg[k] for k in ("ks", "steps", "count", "seed", "refinement_batch_size", "clamp_inset")] == [KS, 15, 1000, 20261127, 4096, 1e-6]
    assert cfg["source_hash"] == sha(ROOT / "scripts/evaluate_ikflow.py")
    assert (V6 / "specification.json").exists()
    spec = specification()
    assert spec["weights_sha256"] == w["weights_sha256"]
    sources = (V6 / "implementation_sha256.txt").read_text().splitlines()
    for name in ("scripts/v6_e1.py", "scripts/v6_common.py"):
        assert sha(ROOT / name) + "  " + name in sources
    return cfg


def fingerprint(model):
    digest = hashlib.sha256()
    for name, tensor in sorted(model.state_dict().items()):
        value = tensor.detach().cpu().numpy()
        digest.update(str((name, value.shape, str(value.dtype))).encode())
        digest.update(value.tobytes())
    return digest.hexdigest()


def init():
    import sys
    sys.path.insert(0, str(ROOT / "external/ikflow"))
    import yaml
    import torch
    from ikflow.model import IkflowModelParameters
    from ikflow.ikflow_solver import IKFlowSolver
    from ikflow.training.lt_model import IkfLitModel  # same imports as train_ikflow
    from jrl.utils import set_seed
    from industrial_cppflow.robot import jrl_robot
    from industrial_cppflow.learning import load_solver

    cfg = check()
    old = read(WEIGHTS / "weights_manifest.json")
    src = ROOT / "external/ikflow/ikflow"
    catalog = src / "model_descriptions.yaml"
    entries = {k: {f: v[f] for f in ("robot_name", "dim_latent_space", "nb_nodes", "coeff_fn_internal_size")}
               for k, v in yaml.safe_load(catalog.read_text()).items()}
    assert all("abb" not in v["robot_name"].lower() and v["coeff_fn_internal_size"] != 512
               for v in entries.values())
    assert not (INIT / "weights_manifest.json").exists()
    INIT.mkdir(exist_ok=True, parents=True)

    def construct():
        set_seed(0)
        robot = jrl_robot(str(URDF))
        hp = IkflowModelParameters()
        hp.nb_nodes, hp.dim_latent_space = 12, 8
        hp.coeff_fn_internal_size, hp.coeff_fn_config, hp.softflow_noise_scale = 512, 3, .001
        assert vars(hp) == old["network"]
        return IKFlowSolver(hp, robot)

    solver = construct()
    h = fingerprint(solver.nn_model)
    assert fingerprint(construct().nn_model) == h
    ref = load_solver(URDF, WEIGHTS).nn_model
    assert h != fingerprint(ref)
    ref.load_state_dict(solver.nn_model.state_dict(), strict=True)
    assert fingerprint(ref) == h
    with (INIT / "best_weights.pkl").open("wb") as out:
        pickle.dump(solver.nn_model.state_dict(), out)
    # evaluate_ikflow records the *training reference* split hash even for step 0.
    shutil.copyfile(WEIGHTS / "dataset.npz", INIT / "dataset.npz")
    files = ["scripts/train_ikflow.py", "scripts/v6_e1.py", "scripts/v6_common.py",
             "scripts/evaluate_ikflow.py", "src/industrial_cppflow/learning.py",
             "src/industrial_cppflow/upstream_adapter.py", "src/industrial_cppflow/tcp_optimization.py",
             "external/ikflow/ikflow/model.py", "external/ikflow/ikflow/model_descriptions.yaml",
             "results/v6/specification.json", str(OLD.relative_to(ROOT) / "metrics.json")]
    meta = dict(network=old["network"], steps=0, seed=0, selection="initialization only",
                dataset_sha256=old["dataset_sha256"], training_examples_seen=0,
                weights_sha256=sha(INIT / "best_weights.pkl"), urdf_sha256=sha(URDF),
                tensor_sha256=h, two_initializations_identical=True, strict_state_dict_load=True,
                torch=torch.__version__, gpu=torch.cuda.get_device_name(), formal_eligible=False)
    write(INIT / "weights_manifest.json", meta)
    write(PUBLIC / "identity.json", dict(initial=meta, trained=old, v3=cfg, catalog=entries,
          upstream=subprocess.check_output(["git", "-C", str(src), "rev-parse", "HEAD"], text=True).strip(),
          hashes={name: sha(ROOT / name) for name in files}))
    write(OUT / "limits.json", np.asarray(solver.robot.actuated_joints_limits).tolist())
    print("Initialized", h)


def validate(r, folder, stage):
    x = read(folder / "result.json")
    stamp = read(folder / "run.json")
    assert stamp["stage"] == stage and stamp["weights_sha256"] == read(INIT / "weights_manifest.json")["weights_sha256"]
    assert x["task"] == r["task"] and x["target_sha256"] == r["target_sha256"]
    assert x["nodes"] == read(V6 / "e1" / r["task"] / "flow/result.json")["nodes"]
    assert x["rounds"][0]["candidate_batch"] == 175
    assert all(a["candidate_batch"] == 125 for a in x["rounds"][1:])
    assert x["trace"][0]["stage"] == "DP" and x["method"] == "flow"
    assert any(t["stage"] != "DP" for t in x["trace"]) or x["trace"][0]["success"] or x["elapsed_s"] >= 50
    first = next((z["seconds"] for z in x["trace"] if z["success"] and z["seconds"] <= 50), None)
    assert first == x["first_valid_s"] and (first is not None) == x["kinematic_success"]
    for name in ("shared", "path"):
        assert sha(folder / (name + ".npz")) == x["detail"][name + "_sha256"]
    return x


def paths(stage, shard, shards):
    from industrial_cppflow.learning import load_solver
    from v6_e1 import trial
    check()
    if stage == "extend":
        gate("pilot")
    solver = load_solver(URDF, INIT)
    meta = read(INIT / "weights_manifest.json")
    assert fingerprint(solver.nn_model) == meta["tensor_sha256"]
    spec = read(V6 / "specification.json")
    for j, r in enumerate(task_population()):
        task = r["task"]
        if (task.startswith("R12_") != (stage == "pilot")) or j % shards != shard:
            continue
        folder = OUT / "paths" / task
        if (folder / "result.json").exists():
            validate(r, folder, stage)
            continue
        target = Target(r, spec["tools"])
        write(folder / "run.json", dict(stage=stage, pid=os.getpid(), shard=shard, shards=shards,
              gpu=os.environ["CUDA_VISIBLE_DEVICES"], start_epoch=time.time(), weights_sha256=meta["weights_sha256"]))
        trial(target, solver, "flow", folder)
        x = validate(r, folder, stage)
        print(task, x["first_valid_s"], round(x["elapsed_s"], 3), len(x["rounds"]), flush=True)


def gate(stage):
    rows = [r for r in task_population() if r["task"].startswith("R12_") == (stage == "pilot")]
    assert len(rows) == (24 if stage == "pilot" else 138)
    records = [validate(r, OUT / "paths" / r["task"], stage) for r in rows]
    info = dict(stage=stage, tasks=len(records), nodes=sum(x["nodes"] for x in records),
                successes=sum(x["kinematic_success"] for x in records), verified=True)
    if not (OUT / (stage + ".json")).exists():
        write(OUT / (stage + ".json"), info)
    print(info)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["init", "pilot", "extend", "gate"])
    parser.add_argument("--shard", type=int, default=0)
    parser.add_argument("--shards", type=int, default=4)
    args = parser.parse_args()
    if args.action == "init":
        init()
    elif args.action == "gate":
        gate("pilot")
        gate("extend")
    else:
        paths(args.action, args.shard, args.shards)
