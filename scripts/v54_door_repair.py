"""Try complete plans for the improved whole-gun door witnesses within the fixed final model."""

import numpy as np
from v5_common import ROOT, load, population, read, sha, write
from v53_cad_plan import WEIGHTS, load_solver
from v54_plan import OUT, fixed_path, tool_matrix
from v54_pose import frames

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import matrix_pose
from industrial_cppflow.robot import SerialRobot

TASKS = ("R12_W008", "R22_W019")


def main():
    policy = read(OUT / "policy.json")["primary"]
    distance = policy["0"]
    choices = [read(OUT / "door_probe" / f"{t}_{distance:g}.json") for t in TASKS]
    entries = {x["task"]: x for x in read(ROOT / "results/v53/final_selection.json")["selected"]}
    rows = {r["task"]: r for r in population()}
    work = [c for c in choices if c["best_full_mm"] is not None and c["best_full_mm"] > 0.0]
    used = []
    if work:
        solver = load_solver("assets/assumption_robot/robot.urdf", str(WEIGHTS))
        robot = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
        x = load(ROOT / rows[work[0]["task"]]["target"])
        scene = ClearanceScene(solver.robot, x["T_C_B0"], 0.020)
        scene.state(robot.limits.mean(1))
        for row in work:
            t = row["task"]
            source = entries[t]
            base = load(ROOT / source["command"])
            original = base["nominal_tcp_target"][base["node_indices"]]
            p = OUT / "attempts" / t
            plan = read(p / "result.json")
            found = 0
            old = {r["key"] for r in plan["trials"]}
            for n, c in enumerate(sorted(row["candidates"], key=lambda x: -x["window_min_mm"])[:6]):
                if c["window_min_mm"] <= 0.0:
                    continue
                key = f"door_{n}"
                if key in old:
                    continue
                params = np.array([c["spin_deg"], c["tilt_deg"], c["drag_deg"]])
                poses = np.array([matrix_pose(x) for x in frames(original, params)])
                result = fixed_path(
                    solver,
                    robot,
                    scene,
                    rows[t],
                    base,
                    key,
                    poses,
                    np.broadcast_to(params, (len(original), 3)),
                    tool_matrix("0", distance),
                )
                item = dict(key=key, kind="tilt_drag", target_node_min_mm=c["window_min_mm"])
                if result is None:
                    plan["trials"].append(dict(**item, status="planning_failed"))
                    continue
                x, method = result
                path = p / (key + ".npz")
                np.savez_compressed(path, **x)
                item.update(command=path.relative_to(ROOT).as_posix(), digest=sha(path), method=method)
                plan["commands"].append(item)
                plan["trials"].append(dict(**item, status="planned"))
                write(p / "available.json", dict(task=t, distance_mm=distance, commands=plan["commands"]))
                found += 1
                if found >= 2:
                    break
            write(p / "result.json", plan)
            used.append(dict(task=t, planned=found, candidate_node_min_mm=row["best_full_mm"]))
    write(OUT / "door_repair_done.json", dict(works=used))
    print(used)


if __name__ == "__main__":
    main()
