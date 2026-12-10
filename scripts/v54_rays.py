"""Diagnose first surface hits along the nominal direction of application."""

import argparse

import numpy as np
from paper_collision_common import VEHICLE, car_arrays
from scipy.spatial import cKDTree
from v5_common import ROOT, load, read, sha, write
from v54_geometry import OUT, history, original

from industrial_cppflow.geometry import pose_matrix

REAR_M = 0.24
FORWARD_M = 0.16
BINS = (0.004, 0.016, 0.064, 0.256, 1.0, np.inf)


class Surface:
    def __init__(self, vertices, faces):
        triangles = vertices[faces]
        centers = triangles.mean(1)
        radii = np.linalg.norm(triangles - centers[:, None, :], axis=2).max(1)
        labels = np.searchsorted(BINS, radii)
        self.groups = []
        for group in np.unique(labels):
            m = labels == group
            self.groups.append((cKDTree(centers[m]), radii[m].max(), triangles[m]))

    def query(self, p, d):
        center = p + d * (FORWARD_M - REAR_M) * 0.5
        half = (REAR_M + FORWARD_M) * 0.5
        hits = []
        for tree, radius, triangles in self.groups:
            near = triangles[tree.query_ball_point(center, half + radius)]
            if len(near) == 0:
                continue
            a, b = near[:, 1] - near[:, 0], near[:, 2] - near[:, 0]
            cross = np.cross(d, b)
            det = np.einsum("ij,ij->i", a, cross)
            ok = np.abs(det) > 1e-14
            safe = np.where(ok, det, 1.0)
            delta = p - near[:, 0]
            u = np.einsum("ij,ij->i", delta, cross) / safe
            q = np.cross(delta, a)
            v = q @ d / safe
            t = np.einsum("ij,ij->i", b, q) / safe
            valid = (
                ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t >= -REAR_M) & (t <= FORWARD_M)
            )
            hits.extend(t[valid])
        return np.unique(np.round(hits, 7))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--adjusted", action="store_true")
    args = parser.parse_args()
    models = {name: Surface(*car_arrays(name)[:2]) for name in VEHICLE}
    if args.adjusted:
        if not all((OUT / f"plan_done_{i}.json").exists() for i in range(6)):
            raise RuntimeError("Wait for the expanded planning shards to finish")
        for f in sorted((OUT / "attempts").glob("*/result.json")):
            plan = read(f)
            for r in plan["commands"]:
                if r["kind"] != "tilt_drag":
                    continue
                file = ROOT / r["command"]
                assert sha(file) == r["digest"]
                x = load(file)
                t = plan["task"]
                out = OUT / "rays_adjusted" / t / (r["key"] + ".json")
                if out.exists():
                    assert read(out)["command_sha256"] == r["digest"]
                    continue
                refs = x["nominal_tcp_target"][x["node_indices"]]
                hits = trace(models, x["T_C_B0"], refs)
                d = plan["distance_mm"]
                first = [next((a for a in node if a[0] >= -d), None) for node in hits]
                write(
                    out,
                    dict(
                        task=t,
                        key=r["key"],
                        command_sha256=r["digest"],
                        distance_mm=d,
                        hits=hits,
                        first=first,
                    ),
                )
                print(t, r["key"], sum(a is not None for a in first), len(first), flush=True)
        return
    for t, entry in history().items():
        f = OUT / "rays" / (t + ".json")
        if f.exists():
            assert read(f)["command_sha256"] == entry["reference_sha256"]
            continue
        k = original(entry)
        refs = k["nominal_tcp_target"][k["node_indices"]]
        traced = trace(models, k["T_C_B0"], refs)
        write(
            f,
            dict(
                task=t,
                command_sha256=entry["reference_sha256"],
                axis="positive active-nozzle axis",
                segment_mm=[-REAR_M * 1000, FORWARD_M * 1000],
                hits=traced,
            ),
        )
        print(t, len(traced), sum(bool(x) for x in traced), flush=True)


def trace(models, base, refs):
    traced = []
    for pose in refs:
        tf = base @ pose_matrix(pose)
        hits = [
            (float(x * 1000), name)
            for name, surface in models.items()
            for x in surface.query(tf[:3, 3], tf[:3, 2])
        ]
        hits.sort()
        traced.append(hits)
    return traced


if __name__ == "__main__":
    main()
