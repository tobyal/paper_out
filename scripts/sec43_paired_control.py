"""R12 only: alternate the two weights on one device to control for cross-batch GPU load."""
import os
import time
import subprocess
import numpy as np
from industrial_cppflow.learning import load_solver
from industrial_cppflow.robot import SerialRobot
from sec43_experiment import (OUT, V6, PUBLIC, INIT, WEIGHTS, URDF, Target, task_population,
                              check, read, write, sha)
from sec43_paths import verify, compare
from v6_common import table, BUDGETS

PAIR = OUT / "paired_r12"
ORDER = ("Ours", "Untrained")


def snap():
    return subprocess.check_output(["nvidia-smi", "-i", os.environ["CUDA_VISIBLE_DEVICES"],
            "--query-gpu=timestamp,index,memory.free,utilization.gpu", "--format=csv,noheader"], text=True).strip()


def run():
    from v6_e1 import trial
    check()
    assert read(OUT/"pilot.json")["verified"]
    rows = [r for r in task_population() if r["task"].startswith("R12_")]
    assert len(rows) == 24
    tools = read(V6/"specification.json")["tools"]
    robot = SerialRobot(URDF)
    records, timing, budgets = [], {key:{} for key in ORDER}, []
    solvers = {}
    for j, r in enumerate(rows):
        t = r["task"]
        target = Target(r, tools)
        for turn, label in enumerate(ORDER if j % 2 == 0 else ORDER[::-1]):
            folder = PAIR/t/label
            weights = WEIGHTS if label=="Ours" else INIT
            if not (folder/"result.json").exists():
                if not solvers:
                    solvers = {l:load_solver(URDF,w) for l,w in zip(ORDER, [WEIGHTS, INIT])}
                write(folder/"run.json", dict(task=t, model=label, weights_sha256=sha(weights/"best_weights.pkl"),
                      first=turn==0, epoch=time.time(), snapshot=snap(), gpu=os.environ["CUDA_VISIBLE_DEVICES"]))
                trial(target, solvers[label], "flow", folder)
            x = read(folder/"result.json")
            m = read(folder/"run.json")
            assert m["weights_sha256"] == sha(weights/"best_weights.pkl") and m["first"] == (turn==0)
            verify(x, folder, target, robot, label)
            # Compare only after the independent run. Historical arrays never seed trial().
            origin = V6/"e1"/t/"flow" if label == "Ours" else OUT/"paths"/t
            equal = {}
            with np.load(origin/"shared.npz") as a, np.load(folder/"shared.npz") as b:
                for key in ("raw", "seed"):
                    equal[key+"_identical"] = bool(np.array_equal(a[key], b[key]))
                    equal[key+"_max_abs_delta"] = float(np.max(np.abs(a[key]-b[key])))
            records.append(dict(task=t, method=label, order=turn+1, gpu=m["gpu"], start_epoch=m["epoch"],
                gpu_snapshot=m["snapshot"], first_valid_s=x["first_valid_s"], success=x["kinematic_success"],
                elapsed_s=x["elapsed_s"], rounds=len(x["rounds"]), result_sha256=sha(folder/"result.json"), **equal))
            if x["kinematic_success"]:
                timing[label][t] = x["first_valid_s"]
            print(t, label, x["first_valid_s"], equal, flush=True)
    assert len({v["gpu"] for v in records}) == 1
    assert len(records)==48
    for name in ORDER:
        for b in BUDGETS:
            n = sum(v<=b for v in timing[name].values())
            budgets.append(dict(method=name, budget_s=b, solved=n, total=24, rate=n/24))
    summary, pairs = compare(timing, "R12", "Untrained")
    table(PUBLIC/"r12_same_gpu_tasks.csv", records)
    table(PUBLIC/"r12_same_gpu_budgets.csv", budgets)
    table(PUBLIC/"r12_same_gpu_pairs.csv", pairs)
    write(PUBLIC/"r12_same_gpu_summary.json", summary)
    print(summary)


if __name__ == "__main__":
    run()
