"""Secondary investigation of unknown nozzle-frame clocking. One transform for every ECCO_75 window."""

import csv

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, population, read, write
from v53_cad_plan import WEIGHTS, ClearanceScene, SerialRobot, flow, load_solver
from v53_plan import run

OUT = ROOT / "results/v53/roll"


def main():
    base = read(ROOT / "results/v53/cad/design.json")
    T = np.asarray(base["configurations"]["relative_75_180"])
    # First align the transverse axis exactly normal to the shaft, resolving a
    # small tilt of the physical flats. Additional rolls are sensitivity trials.
    projected = float(np.degrees(np.arctan2(-T[2, 0], T[2, 1])))
    models = {}
    records = {}
    for angle in [projected, -5, 5, -10, 10, -15, 15, -20, 20, -30, 30, -45, 45]:
        key = "tangent75" if angle == projected else f"roll75_{angle:+}"
        M = T.copy()
        M[:3, :3] = T[:3, :3] @ Rotation.from_euler("z", angle, degrees=True).as_matrix()
        assert np.allclose(M[:3, 2], T[:3, 2])
        models[key] = M.tolist()
        records[key] = dict(roll_deg=angle, axial_displacement_mm=0)
    for length in [10, 20, 30, 50]:
        key = f"axial75_{length}"
        M = T.copy()
        M[:3, 3] += length * 0.001 * T[:3, 2]
        models[key] = M.tolist()
        records[key] = dict(roll_deg=0, axial_displacement_mm=length)
    pilot = ["R12_W006", "R22_W017", "R11_W031", "R21_W003", "R11_W009", "R21_W044"]
    write(
        OUT / "design.json",
        dict(
            configurations=models,
            parameter=records,
            pilot=pilot,
            role="exploratory diagnostic after two source-rail model regressions",
        ),
    )
    tasks = [
        r["task"]
        for r in csv.DictReader((ROOT / "results/aggregate/v52/tool_mapping.csv").open())
        if r["tool"].split("_")[1] == "75"
    ]
    rows = {r["task"]: r for r in population()}
    model = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    solver = load_solver("assets/assumption_robot/robot.urdf", str(WEIGHTS))
    scene = ClearanceScene(solver.robot, load(ROOT / rows[pilot[0]]["target"])["T_C_B0"], 0.020)
    scene.state(model.limits.mean(1))
    scene.distances(model.limits.mean(1))
    choices = []
    for key, mat in models.items():
        successes = []
        for t in pilot:
            r = run(scene, model, rows[t], key, np.asarray(mat), "secondary_pilot", root=OUT / "pilot")
            if r["geometry_precheck"]:
                successes.append(t)
            if t == pilot[1] and len(successes) < 2:
                break
        choices.append(dict(key=key, passed=successes))
        write(OUT / "pilot.json", choices)
    keys = [x["key"] for x in choices if len(x["passed"]) == len(pilot)]
    if not keys:
        keys = [x["key"] for x in choices if len(x["passed"]) >= 5]
    attempts = []
    for key in keys[:3]:
        write(OUT / "candidate.json", dict(key=key))
        good = []
        mat = np.asarray(models[key])
        for t in pilot + [t for t in tasks if t not in pilot]:
            r = flow(solver, model, scene, rows[t], key, mat, root=OUT)
            if not r["geometry_precheck"]:
                r = run(scene, model, rows[t], key, mat, "secondary_full", root=OUT)
            if r["geometry_precheck"]:
                good.append(t)
        attempts.append(dict(key=key, passed=good))
        if len(good) == len(tasks):
            break
    write(OUT / "planned_75.json", dict(attempts=attempts, tasks=tasks, choices=choices))


if __name__ == "__main__":
    main()
