"""Infer relative end geometry from repeated trimmed CAD surfaces, not RAPID names."""

import numpy as np
from scipy.spatial.transform import Rotation
from v5_common import ROOT, load, population, read, sha, write
from v51_rail_probe import solutions

from industrial_cppflow.geometry import pose_matrix
from industrial_cppflow.robot import SerialRobot

OUT = ROOT / "results/v53"


def unit(v):
    return v / np.linalg.norm(v)


def heads():
    source = read(OUT / "step_faces.json")
    faces = {x["id"]: x for x in source["faces"]}
    models = []
    for first in [490, 501, 513]:

        def row(i):
            return faces[first + i]

        def center(i):
            return np.array(row(i)["centroid"])

        caps = [row(i) for i in [0, 1, 3, 4]]
        assert all(r["type"] == "Sphere" and abs(r["radius"] - 10) < 1e-6 for r in caps)
        o = np.array(caps[0]["center"])
        assert max(np.linalg.norm(np.array(r["center"]) - o) for r in caps) < 1e-6
        axis = np.array(row(6)["axis"])
        if (center(0) - o) @ axis < 0:
            axis = -axis
        for i in [6, 8]:
            r = row(i)
            assert r["type"] == "Cylinder" and abs(r["radius"] - 6.25) < 1e-6
            assert (
                abs(abs(np.dot(axis, r["axis"])) - 1) < 1e-8
                and np.linalg.norm(np.cross(np.array(r["center"]) - o, axis)) < 1e-5
            )
        second = 9 if first == 490 else 10
        side = center(second) - center(7)
        x = unit(side - axis * (side @ axis))
        y = unit(np.cross(axis, x))
        assert abs(abs(np.dot(row(7)["axis"], x)) - 1) < 1e-6
        R = np.stack([x, y, axis], axis=1)
        tip = o + 10 * axis
        angle = float(np.degrees(np.arccos(np.clip(axis[2], -1, 1))))
        models.append(
            dict(
                face=first,
                axis=axis,
                angle=angle,
                R=R,
                tip=tip,
                centroids=[center(i) for i in [0, 1, 3, 4, 5, 6, 7, 8, second]],
            )
        )
    return models


def main():
    models = heads()
    B = models[0]
    C = {}
    records = []
    names = ["0", "45", "75"]
    for name, h in zip(names, models):
        R = B["R"].T @ h["R"]
        p = np.array([0.0, 0.0, 0.590]) + B["R"].T @ (h["tip"] - B["tip"]) / 1000
        local = (np.asarray(h["centroids"]) - h["tip"]) @ h["R"]
        base = (np.asarray(B["centroids"]) - B["tip"]) @ B["R"]
        # STEP face IDs of congruent patches may be permuted.
        from scipy.spatial.distance import cdist

        distances = cdist(local, base)
        rms = np.sqrt(np.mean(distances.min(1) ** 2))
        records.append(
            dict(
                label=name,
                first_face=h["face"],
                tilt_deg=h["angle"],
                apex_mm=h["tip"].tolist(),
                outward=h["axis"].tolist(),
                basis=h["R"].tolist(),
                separation_from_first_mm=float(np.linalg.norm(h["tip"] - B["tip"])),
                paired_centroid_rms_mm=float(rms),
            )
        )
        for angle in [0, 90, 180, 270]:
            spin = Rotation.from_euler("z", angle, degrees=True).as_matrix()
            for kind, rot, trans in [
                ("relative", R, p),
                ("native", h["R"], h["tip"] / 1000),
                ("orientation", R, np.array([0.0, 0.0, 0.590])),
            ]:
                T = np.eye(4)
                T[:3, :3] = rot @ spin
                T[:3, 3] = trans
                C[f"{kind}_{name}_{angle}"] = T.tolist()
    reference = read(OUT / "design.json")["configurations"]["base"]
    assert np.allclose(C["relative_0_0"], reference, rtol=0, atol=1e-10)
    C["relative_0_0"] = reference
    C["base"] = C["relative_0_0"]
    des = dict(
        geometry=records,
        configurations=C,
        pilot=read(OUT / "design.json")["pilot"],
        source=sha(OUT / "step_faces.json"),
        role="Nominal relative head hypothesis, calibrated ECCO tooldata unavailable",
    )
    write(OUT / "cad/design.json", des)
    print(records, flush=True)
    robot = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    fixed = robot.joints[-1][2]
    results = []
    for row in population():
        t = row["task"]
        m = read(ROOT / "data/processed/tasks" / t / "metadata.json")
        name = m["tool"].split("_")[1]
        d = load(ROOT / row["target"])
        lim = robot.limits.copy()
        lim[0] = d["rail_limits_m"]
        for k, T in C.items():
            if k != "base" and k.split("_")[1] != name:
                continue
            matches = 0
            reach = 0
            idx = d["original_sample_indices"]
            assert len(idx) == len(m["targets"])
            off = d["T_F_TCP"] @ np.linalg.inv(T) @ np.linalg.inv(fixed)
            for j, rt in zip(idx, m["targets"]):
                rail = rt["extax"][0] / 1000
                qs = solutions(pose_matrix(d["target"][j]) @ off, [rail], lim)
                reach += int(len(qs) > 0)
                cf = rt["confdata"][:3]
                for q in qs:
                    if all(
                        any(
                            lim[a, 0] <= v <= lim[a, 1] and np.floor(v / (np.pi / 2)) == c
                            for v in q[a] + 2 * np.pi * np.arange(-2, 3)
                        )
                        for a, c in zip([1, 4, 6], cf)
                    ):
                        matches += 1
                        break
            results.append(
                dict(
                    task=t,
                    tool=name,
                    config=k,
                    original_points=len(idx),
                    rail_ik=reach,
                    quadrant_matches=matches,
                )
            )
    write(OUT / "cad/confdata.json", results)


if __name__ == "__main__":
    main()
