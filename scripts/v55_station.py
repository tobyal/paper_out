"""Read-only identification of the paired RAPID operations and the closure CAD state."""

import re
import zipfile
from collections import Counter

import numpy as np
from pxr import Usd, UsdGeom
from v5_common import ROOT, read, sha, write
from v55_model import HARD, OUT, V54, Process, row_data


def product_structure(path):
    import xml.etree.ElementTree as ET

    with zipfile.ZipFile(path) as z:
        roots = [n for n in z.namelist() if n.lower().endswith(".3dxml")]
        names = []
        placements = 0
        for n in roots:
            f = ET.fromstring(z.read(n))
            for e in f.iter():
                tag = e.tag.split("}")[-1]
                if tag == "RelativeMatrix":
                    placements += 1
                if tag in ("Reference3D", "Instance3D"):
                    names.append(e.get("name", ""))
        tokens = Counter(
            key
            for name in names
            for key in ("door", "closure", "hinge", "hood", "tailgate")
            if key in name.lower()
        )
        return dict(
            members=len(z.namelist()),
            xml=len(roots),
            placements=placements,
            names=len(names),
            matched_tokens=dict(tokens),
            source_sha256=sha(path),
        )


def main():
    work = ROOT / "data/raw/涂装工站"
    proof = {}
    mats = []
    for t in HARD:
        row, d = row_data(t)
        p = Process(t, d)
        mats.append(p.world)
        data = read(ROOT / "data/processed/tasks" / t / "metadata.json")
        src = work / data["source_file"]
        digest = sha(src)
        assert digest == data["source_sha256"]
        lines = src.read_text(encoding="utf-8-sig").splitlines()
        motion = []
        for m in data["moves"]:
            assert lines[m["line"] - 1].strip() == m["raw"].strip()
            motion.append(dict(line=m["line"], instruction=m["raw"].strip()))
        regex = re.compile(r"\b(?:door\w*|hood\w*|closure\w*|tailgate\w*|decklid\w*|hinge\w*)\b", re.I)
        control = [(i, line.strip()) for i, line in enumerate(lines, 1) if regex.search(line)]
        previous = read(V54 / "selections.json")["expanded_process"][t]
        gun = read(V54 / "verified" / t / previous["key"] / "gun.json")
        trace = read(V54 / "rays" / (t + ".json"))
        offsets = [min(h, key=lambda x: abs(x[0]))[0] for h in trace["hits"] if h]
        proof[t] = dict(
            tool=data["tool"],
            workobject=data["wobj"],
            source_sha256=digest,
            source_motion=motion,
            operation_keyword_matches=control,
            discrete_nodes=len(p.reference),
            program_points=len(d["original_sample_indices"]),
            source_gun_hit_queries=gun["hit_queries"][:3],
            lod_gun_hit_queries=gun["hit_queries"][3:6],
            original_nearest_ray_mm=[min(offsets), max(offsets)],
            windows=read(V54 / "selections.json")["expanded_process"][t]["key"],
        )
    a, b = mats
    flip = np.diag([1.0, -1.0, 1.0])
    delta = a[:, :3, 3] - b[:, :3, 3] @ flip
    sa = a[:, :3, 2]
    sb = b[:, :3, 2] @ flip
    deg = np.rad2deg(np.arccos(np.clip(np.sum(sa * sb, axis=1), -1, 1)))
    pair = dict(
        reflection_position_max_mm=float(np.linalg.norm(delta, axis=1).max() * 1000.0),
        reflection_axis_max_deg=float(deg.max()),
    )
    stage_files = list(work.glob("车门*/*.usd")) + list(work.glob("Hercules PVC*/*.usd"))
    archives = [p for p in (work / "3DXML").glob("*.3dxml") if "closure" in p.name.lower()]
    stages = []
    for path in stage_files:
        s = Usd.Stage.Open(str(path), load=Usd.Stage.LoadNone)
        if not s:
            continue
        prims = list(s.Traverse())
        named = [p.GetName() for p in prims if re.search(r"(?i)door|closure|hinge|pvc", p.GetName())]
        stages.append(
            dict(
                name=path.name,
                source_sha256=sha(path),
                meshes=sum(p.IsA(UsdGeom.Mesh) for p in prims),
                time_samples=sum(
                    a.GetNumTimeSamples()
                    for p in prims
                    for a in p.GetAttributes()
                    if a.GetName().startswith("xformOp:")
                ),
                metres_per_unit=UsdGeom.GetStageMetersPerUnit(s),
                up_axis=UsdGeom.GetStageUpAxis(s),
                named=named[:100],
            )
        )
    archive = product_structure(archives[0]) if archives and zipfile.is_zipfile(archives[0]) else None
    record = dict(
        operations=proof,
        paired=pair,
        usd=stages,
        closure_3dxml=archive,
        closure_timing_confirmed=False,
        target_triangle_assignment_confirmed=False,
    )
    write(OUT / "station_evidence.json", record)
    print(pair, [(x["name"], x["meshes"], x["time_samples"]) for x in stages], archive, flush=True)


if __name__ == "__main__":
    main()
