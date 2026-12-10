"""Rebind all retained V5.4 geometry and verify the frozen evidence by SHA256."""

import hashlib

import numpy as np
from v5_common import ROOT, clear, load, read, sha, write
from v55_model import OUT, V54


def hash_file(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    identity = {}
    group = []
    for tag in ("baseline", "experiments"):
        f = ROOT / "deliveries" / f"v54_{tag}_20261210.manifest.json"
        a = read(f)
        for name, digest in a["files"].items():
            assert hash_file(ROOT / name) == digest, name
        assert not set(a["files"]) & set(identity)
        identity.update(a["files"])
        group.append(dict(part=tag, files=len(a["files"]), sha256=sha(f)))
        print(group[-1], flush=True)
    rows = []
    record = read(V54 / "selections.json")
    for scenario in ("expanded_strict", "expanded_process"):
        for t, r in record[scenario].items():
            p = ROOT / r["command"]
            assert identity[r["command"]] == r["digest"]
            assert sha(p) == r["digest"]
            x = load(p)
            assert r["body_pass"] and r["isaac_pass"]
            folder = V54 / "verified" / t / r["key"]
            prior = read(folder / "result.json")
            assert prior["digest"] == r["digest"] and prior["body_pass"] and prior["gun_self_pass"]
            for label in ("coarse", "dense"):
                a = read(folder / label / "summary.json")
                file = folder / label / "queries.npz"
                assert (
                    identity[file.relative_to(ROOT).as_posix()]
                    == a["query_sha256"]
                    == prior["arms"][label]["query_sha256"]
                )
                assert clear(a) and a["unresolved_leaves"] == 0
                q = load(file)
                expected = x["q"][x["node_indices"]] if label == "coarse" else x["q"]
                assert np.array_equal(q["q"][q["node"]], expected)
                inclusion = read(folder / (label + "_inclusion") / "summary.json")
                assert inclusion["passed"] and inclusion["identity"]["query_sha256"] == a["query_sha256"]
            g = read(folder / "gun.json")
            assert (
                bool(
                    not g["unresolved"]
                    and min(g["lower_mm"][:6]) > 20.0
                    and min(g["lower_mm"][6:]) > 0.0
                    and not any(g["hit_queries"])
                )
                == r["full"]
            )
            rows.append(
                dict(
                    task=t,
                    campaign=scenario,
                    command_sha256=r["digest"],
                    gun_full=r["full"],
                    geometry_bound=True,
                )
            )
    assert (
        len(rows) == 324 and sum(x["gun_full"] for x in rows if x["campaign"] == "expanded_process") == 160
    )
    write(OUT / "retained_geometry.json", dict(files=len(identity), archives=group, rows=rows))
    print("BINDINGS", len(rows), flush=True)


if __name__ == "__main__":
    main()
