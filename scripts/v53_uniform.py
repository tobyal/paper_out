"""Shared standoff across all heads. Lock one offset on raw CAD intersections before planning."""

import argparse
import csv
import time

import numpy as np
from v5_common import ROOT, load, population, read, write
from v53_cad_plan import WEIGHTS, ClearanceScene, SerialRobot, flow, load_solver
from v53_plan import run

STUDY = ROOT / "results/v53"
OUT = STUDY / "uniform"


def design():
    while len(list((STUDY / "standoff").glob("*.json"))) < 162:
        time.sleep(4)
    rows = [read(p) for p in sorted((STUDY / "standoff").glob("*.json"))]
    sweep = []
    for i, a in enumerate(rows[0]["results"]):
        group = [r["results"][i] for r in rows]
        sweep.append(
            dict(
                offset_mm=a["offset_mm"],
                hit_windows=sum(bool(x["hits"]) for x in group),
                hit_states=sum(len(x["hits"]) for x in group),
            )
        )
    best = min(sweep, key=lambda r: (r["hit_windows"], r["hit_states"], r["offset_mm"]))
    source = read(STUDY / "cad/design.json")["configurations"]
    matrices = {}
    for label, k in [("0", "base"), ("45", "relative_45_0"), ("75", "relative_75_180")]:
        T = np.array(source[k])
        T[:3, 3] += best["offset_mm"] * 0.001 * T[:3, 2]
        matrices["common_" + label] = T.tolist()
    write(
        OUT / "design.json",
        dict(
            configurations=matrices,
            chosen=best,
            sweep=sweep,
            rule="Minimum intersecting task count, then minimum intersecting reference-node count, then shortest standoff. Same nozzle-axis distance for all three tools.",
        ),
    )
    print(best, flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("i", type=int)
    p.add_argument("count", type=int)
    a = p.parse_args()
    if a.i < 0:
        design()
        return
    tasks = {
        r["task"]: r["tool"].split("_")[1]
        for r in csv.DictReader((ROOT / "results/aggregate/v52/tool_mapping.csv").open())
    }
    rows = sorted(population(), key=lambda r: -r["nodes"])[a.i :: a.count]
    robot = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    solver = load_solver("assets/assumption_robot/robot.urdf", str(WEIGHTS))
    scene = ClearanceScene(solver.robot, load(ROOT / rows[0]["target"])["T_C_B0"], 0.020)
    scene.state(robot.limits.mean(1))
    scene.distances(robot.limits.mean(1))
    while not (OUT / "design.json").exists():
        time.sleep(3)
    configs = read(OUT / "design.json")["configurations"]
    for row in rows:
        key = "common_" + tasks[row["task"]]
        T = np.array(configs[key])
        r = flow(solver, robot, scene, row, key, T, root=OUT)
        if not r["geometry_precheck"]:
            run(scene, robot, row, key, T, "common", root=OUT)
    write(OUT / f"plan_done_{a.i}.json", dict(tasks=[r["task"] for r in rows]))


if __name__ == "__main__":
    main()
