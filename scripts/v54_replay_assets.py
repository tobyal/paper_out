"""Prepare the full visible gun and the full-cohort replay queue."""

import numpy as np
from v5_common import ROOT, load, read, sha, write
from v54_geometry import OUT, V53, gun_mesh, history

REPRESENTATIVES = {"R12_W007", "R12_W008", "R21_W003", "R22_W018", "R22_W019", "R11_W009"}


def task(t, ref, dest, video=False):
    ref = ROOT / ref
    capture = max(1, len(load(ref)["q"]) // 80) if video else 0
    return dict(
        task=t,
        reference=ref.relative_to(ROOT).as_posix(),
        reference_sha256=sha(ref),
        output=dest.relative_to(ROOT).as_posix(),
        capture_stride=capture,
    )


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    asset = OUT / "isaac_gun.npz"
    if not asset.exists():
        mesh = gun_mesh()
        reg = read(V53 / "gun/registration.json")
        np.savez_compressed(
            asset,
            registration=np.array(reg["flange_to_cad"]),
            vertices_m=np.array(mesh.vertices) * 0.001,
            triangles=np.array(mesh.faces),
            source_sha256=reg["sha256"],
        )
    queue = [
        task("v53__" + t, e["command"], OUT / "isaac" / "baseline" / t, t in REPRESENTATIVES)
        for t, e in history().items()
    ]
    write(OUT / "baseline_queue.json", dict(tasks=queue, complete=True))


if __name__ == "__main__":
    main()
