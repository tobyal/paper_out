"""Isolate rotation and translation at identical programmed rail values with independent geometry."""

import csv

import numpy as np
from v5_common import ROOT, load, population, read, write
from v51_rail_probe import solutions
from v51_rigid_wrist import AuditScene, distances, xyz

from industrial_cppflow.geometry import pose_matrix

OUT = ROOT / "results/v53"


def main():
    model = read(OUT / "cad/design.json")
    scene = AuditScene()
    fixed = scene.robot.joints[-1][2]
    m = scene.meshes["link_6"]
    verts = xyz(m["origin"], m["vertices"])
    difficult = {
        r["task"]: r for r in csv.DictReader((ROOT / "results/aggregate/v52/difficult_tasks.csv").open())
    }
    for row in population():
        t = row["task"]
        meta = read(ROOT / "data/processed/tasks" / t / "metadata.json")
        name = meta["tool"].split("_")[1]
        dest = OUT / "ablation" / (t + ".json")
        if name == "0" or dest.exists():
            continue
        key = read(OUT / "cad" / ("selection_" + name + ".json"))["key"]
        d = load(ROOT / row["target"])
        orig = d["T_F_TCP"]
        cad = np.array(model["configurations"][key])
        lim = scene.robot.limits.copy()
        lim[0] = d["rail_limits_m"]
        scene.base(d["T_C_B0"])
        rotate = orig.copy()
        rotate[:3, :3] = cad[:3, :3]
        translate = orig.copy()
        translate[:3, 3] = cad[:3, 3]
        native = np.array(model["configurations"][key.replace("relative", "native")])
        original = set(map(int, d["original_sample_indices"]))
        witness = int(difficult[t]["witness"]) if t in difficult else None
        js = sorted(original | ({witness} if witness is not None else set()))
        evidence = []
        for tag, T in [
            ("shared", orig),
            ("translation", translate),
            ("rotation", rotate),
            ("relative", cad),
            ("native", native),
        ]:
            off = np.linalg.inv(T) @ np.linalg.inv(fixed)
            pad = (
                0.10001
                + 2000
                * np.sin(np.deg2rad(0.1) / 2)
                * np.linalg.norm(verts - (fixed @ T)[:3, 3], axis=1).max()
            )
            for j in js:
                frame = pose_matrix(d["target"][j]) @ orig @ off
                d6 = float(min(distances(scene, "link_6", frame)))
                qs = solutions(frame, [d["external_axis_m"][j]], lim)
                finite = []
                for q in qs:
                    ds, h = scene.query(q)
                    if h[42:].any() or ds[42:].min() <= 0:
                        continue
                    env = ds[:42].reshape(2, 7, 3).min(axis=(0, 2)) * 1000
                    finite.append(
                        dict(
                            all_mm=float(min(env)),
                            upstream_mm=float(min(env[:5])),
                            wrist_mm=float(min(env[5:])),
                            closest=int(env.argmin()),
                        )
                    )
                evidence.append(
                    dict(
                        task=t,
                        tool=name,
                        variant=tag,
                        node=j,
                        raw=j in original,
                        witness=j == witness,
                        link6_mm=d6,
                        wrist_upper_mm=float(d6 + pad),
                        ik_branches=len(qs),
                        self_free=len(finite),
                        best_total_mm=max((a["all_mm"] for a in finite), default=None),
                        upstream_ok=any(a["upstream_mm"] > 20 for a in finite),
                        wrist_ok=any(a["wrist_mm"] > 20 for a in finite),
                        jointly_clear=any(a["all_mm"] > 20 for a in finite),
                    )
                )
        write(dest, dict(rows=evidence, task=t, target_sha256=row["target_sha256"], config=key))
        print(t, len(evidence), flush=True)


if __name__ == "__main__":
    main()
