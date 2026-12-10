"""RAPID quarter-turn consistency is descriptive only. No axis sign is changed in the planner."""

import numpy as np
from v5_common import ROOT, load, population, read, write
from v51_rail_probe import solutions

from industrial_cppflow.geometry import pose_matrix
from industrial_cppflow.robot import SerialRobot

OUT = ROOT / "results/v53"


def main():
    model = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    C = read(OUT / "cad/design.json")["configurations"]
    keys = {"0": "base", "45": "relative_45_0", "75": "relative_75_180"}
    rows = []
    for r in population():
        m = read(ROOT / "data/processed/tasks" / r["task"] / "metadata.json")
        tool = m["tool"].split("_")[1]
        d = load(ROOT / r["target"])
        L = model.limits.copy()
        L[0] = d["rail_limits_m"]
        for k in sorted(set(["base", keys[tool]])):
            off = d["T_F_TCP"] @ np.linalg.inv(C[k]) @ np.linalg.inv(model.joints[-1][2])
            for j, target in zip(d["original_sample_indices"], m["targets"]):
                q = solutions(pose_matrix(d["target"][j]) @ off, [target["extax"][0] / 1000], L)
                cf = np.asarray(target["confdata"][:3])
                ids = [1, 4, 6]
                for signs in [(1, 1, 1), (-1, 1, 1), (1, -1, 1), (1, 1, -1), (-1, -1, -1)]:
                    turns = q[:, ids, None] + 2 * np.pi * np.arange(-2, 3)
                    ok = (turns >= L[ids, 0, None]) & (turns <= L[ids, 1, None])
                    quadrant = np.floor(turns * np.array(signs)[None, :, None] / (np.pi / 2))
                    matches = (ok & (quadrant == cf[None, :, None])).any(2)
                    rows.append(
                        dict(
                            tool=tool,
                            model=k,
                            signs=str(signs),
                            points=1,
                            eligible=int(len(q) > 0),
                            cf1=int(matches[:, 0].any()),
                            cf4=int(matches[:, 1].any()),
                            cf6=int(matches[:, 2].any()),
                            all_three=int(matches.all(1).any()),
                        )
                    )
    out = []
    for tool, k, s in sorted(set((r["tool"], r["model"], r["signs"]) for r in rows)):
        group = [r for r in rows if (r["tool"], r["model"], r["signs"]) == (tool, k, s)]
        out.append(
            dict(
                tool=tool,
                model=k,
                signs=s,
                **{
                    key: sum(r[key] for r in group)
                    for key in ["points", "eligible", "cf1", "cf4", "cf6", "all_three"]
                },
            )
        )
    write(OUT / "quadrants.json", out)
    for x in out:
        if x["signs"] == "(1, 1, 1)":
            print(x)


if __name__ == "__main__":
    main()
