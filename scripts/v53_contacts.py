"""Attribute whole-tool surface hits to body parts at commanded states and bound their location on the tool."""

import fcl
import numpy as np
import trimesh
import v53_uniform_verify as verify
from v5_common import ROOT, load, read, sha, write
from v42_common import VEHICLE

OUT = ROOT / "results/v53"


def main():
    verify.prepare_gun()
    scene = verify.scene
    mesh = trimesh.load_mesh(next((ROOT / "data/raw/涂装工站").glob("*F2.obj")), process=False)
    heads = {r["label"]: r for r in read(OUT / "cad/design.json")["geometry"]}
    request = fcl.CollisionRequest(num_max_contacts=1, enable_contact=True)
    objects = scene.cars + scene.lods
    files = sorted((OUT / "uniform/plan").glob("*/*/command.npz"))
    assert len(files) == 162
    for path in files:
        t = path.parent.name
        output = OUT / "contacts" / (t + ".json")
        digest = sha(path)
        assert digest == read(path.parent / "result.json")["command_sha256"]
        if output.exists():
            assert read(output)["command_sha256"] == digest
            continue
        name = path.parent.parent.name.split("_")[1]
        head = heads[name]
        d = load(path)
        scene.base(d["T_C_B0"])
        hits = []
        for i, q in enumerate(d["q"]):
            G = scene.robot.transforms(q)[0]["flange"] @ verify.registration
            verify.gun.setTransform(fcl.Transform(G[:3, :3], G[:3, 3]))
            for j, other in enumerate(objects):
                result = fcl.CollisionResult()
                if not fcl.collide(verify.gun, other, request, result):
                    continue
                c = result.contacts[0]
                assert 0 <= c.b1 < len(mesh.faces)
                tri = np.asarray(mesh.triangles[c.b1])
                axial = (tri - head["apex_mm"]) @ head["outward"]
                # One returned triangle is a witness, not necessarily the deepest contact.
                hits.append(
                    dict(
                        index=i,
                        model="source" if j < 3 else "lod",
                        part=list(VEHICLE)[j % 3],
                        triangle=int(c.b1),
                        axial_min_mm=float(axial.min()),
                        axial_max_mm=float(axial.max()),
                    )
                )
        write(output, dict(task=t, tool=name, command_sha256=digest, states=len(d["q"]), contacts=hits))
        if hits:
            print(t, len(hits), hits[0], flush=True)


if __name__ == "__main__":
    main()
