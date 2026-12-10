"""Matched tool-frame hypotheses with unchanged RAPID TCPs. No fitted station transforms."""

import csv

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, population, read, write
from v51_rigid_wrist import AuditScene, distances, xyz

from industrial_cppflow.geometry import pose_matrix

OUT = ROOT / "results/v53"
PILOT = {
    "75": ["R11_W006", "R11_W009", "R11_W048", "R12_W003", "R12_W006", "R12_W023", "R12_W024"],
    "45": ["R11_W027", "R11_W043", "R11_W044", "R12_W001"],
}


def table(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def configs():
    result = {}

    def add(key, R, t):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = t
        result[key] = T

    I = np.eye(3)
    p = np.array([0.0, 0.0, 0.590])
    end = (
        np.array(read(ROOT / "results/v52/sensitivity_config.json")["translation_mm"]["eccentric_envelope"])
        / 1000
    )
    add("base", I, p)
    add("end", I, end)
    for axis in ["x", "y"]:
        for angle in [-30, -15, 15, 30]:
            R = Rotation.from_euler(axis, angle, degrees=True).as_matrix()
            add(f"frame_{axis}{angle:+}", R, p)
            add(f"mount_{axis}{angle:+}", R, R @ p)
            if abs(angle) == 15:
                add(f"end_{axis}{angle:+}", R, end)
    return result


def main():
    C = configs()
    status = {
        r["task"]: r["whole_path_passed"] == "True"
        for r in table(ROOT / "results/aggregate/v52/whole_path_status.csv")
    }
    write(
        OUT / "design.json",
        dict(
            configurations={k: v.tolist() for k, v in C.items()},
            pilot=PILOT,
            role="Elicitation on left stations; axes are defined in nominal flange coordinates. Rotation amplitudes are sensitivity levels independent of tool names.",
        ),
    )
    scene = AuditScene()
    fixed = scene.robot.joints[-1][2]
    mesh = scene.meshes["link_6"]
    vertices = xyz(mesh["origin"], mesh["vertices"])
    rows = {r["task"]: r for r in population()}
    for tool, ts in PILOT.items():
        for t in ts:
            row = rows[t]
            d = load(ROOT / row["target"])
            scene.base(d["T_C_B0"])
            N = len(d["target"])
            orig = d["T_F_TCP"]
            assert np.allclose(orig, C["base"])
            js = {0, N // 2, N - 1}
            w = ROOT / "results/v51/wrist" / (t + ".json")
            if w.exists():
                js.add(min(read(w)["nodes"], key=lambda x: x["link6_upper_mm"])["node"])
            g = ROOT / "results/v51/gap_distance" / (t + ".json")
            if g.exists():
                js.add(read(g)["node"])
            for k, T in C.items():
                dst = OUT / "screen" / k / (t + ".json")
                if dst.exists():
                    continue
                off = np.linalg.inv(T) @ np.linalg.inv(fixed)
                pad = (
                    0.10001
                    + 2000
                    * np.sin(np.deg2rad(0.1) / 2)
                    * np.linalg.norm(vertices - (fixed @ T)[:3, 3], axis=1).max()
                )
                ds = [
                    float(min(distances(scene, "link_6", pose_matrix(d["target"][j]) @ orig @ off)))
                    for j in sorted(js)
                ]
                upper = float(min(ds) + pad)
                write(
                    dst,
                    dict(
                        tool=tool,
                        task=t,
                        config=k,
                        previous=status[t],
                        node_ids=sorted(js),
                        surface_mm=ds,
                        upper_min_mm=upper,
                        blocked=upper < 20,
                    ),
                )
            print(t, flush=True)
    for tool, ts in PILOT.items():
        order = []
        for k, T in C.items():
            r = [read(OUT / "screen" / k / (t + ".json")) for t in ts]
            prior_loss = sum(x["blocked"] and x["previous"] for x in r)
            blocked = sum(x["blocked"] for x in r)
            # Rank the pilot by loss of previous passes, blocked windows, then
            # clipped worst/summed witness clearance. All model alternatives stay recorded.
            vals = [min(min(x["surface_mm"]), 50) for x in r]
            rot = Rotation.from_matrix(T[:3, :3]).magnitude()
            order.append(dict(key=k, score=[prior_loss, blocked, -min(vals), -sum(vals), rot], pilot=ts))
        order.sort(key=lambda r: r["score"])
        write(OUT / ("rank_" + tool + ".json"), order)
        print(tool, order[:3], flush=True)


if __name__ == "__main__":
    main()
