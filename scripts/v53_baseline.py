"""Rebind the historical paths to input TCPs and create a fresh headless replay queue."""

import numpy as np
from v5_common import OUT, ROOT, clear, load, population, read, sha, write

from industrial_cppflow.geometry import angular_distance, slerp, tool_poses

NEW = ROOT / "results/v53"


def main():
    old = {x["task"]: x for x in read(OUT / "final_selection.json")["selection"]}
    h = ROOT / "results/v51"
    supp = read(h / "commands/R11_W030/selected.json")
    v = h / "validation/R11_W030"
    old["R11_W030"] = dict(
        dense_reference=supp["reference"],
        reference_sha256=supp["reference_sha256"],
        dense_audit=str(v / "commands_fcl"),
        final_audit=str(v / "original_nodes_fcl"),
    )
    verification = read(OUT / "geometry_evidence_verification.json")
    assert verification["status"] == "PASSED"
    traces = {(r["task"], r["stage"]): r["query_sha256"] for r in verification["records"]}
    queue = []
    results = []
    for row in population():
        task = row["task"]
        if task not in old:
            continue
        r = old[task]
        f = ROOT / r["dense_reference"]
        assert sha(f) == r["reference_sha256"]
        x = load(f)
        d = load(ROOT / row["target"])
        assert sha(ROOT / row["target"]) == row["target_sha256"]
        for k in ["T_C_B0", "T_F_TCP", "T_C_O"]:
            assert np.array_equal(x[k], d[k])

        def interpolate(target, mapping):
            mapped = []
            for j, t in mapping:
                j = int(j)
                mapped.append(
                    np.r_[
                        target[j, :3] * (1 - t) + target[j + 1, :3] * t,
                        slerp(target[j, 3:], target[j + 1, 3:], t),
                    ]
                )
            return np.array(mapped)

        target = tool_poses(d["target"], d["T_F_TCP"])
        if "path" in r:
            parent = load(ROOT / r["path"])
            if "source_sample_mapping" in parent:
                target = interpolate(target, parent["source_sample_mapping"])
        rr = interpolate(target, x["sample_mapping"])
        expected = x["nominal_tcp_target"]
        assert (
            np.max(np.linalg.norm(rr[:, :3] - expected[:, :3], axis=1)) < 1e-7
            and np.max(angular_distance(rr[:, 3:], expected[:, 3:])) < 1e-6
        ), task
        item = dict(task=task, states=len(rr), reference_sha256=sha(f))
        for z, stage in [("final_audit", "path"), ("dense_audit", "dense")]:
            folder = ROOT / r[z]
            s = read(folder / "summary.json")
            a = load(folder / "queries.npz")
            assert (
                sha(folder / "queries.npz") == s["query_sha256"]
                and clear(s)
                and not a["intersection"].any()
            )
            if task == "R11_W030":
                inc = read(
                    v
                    / (("commands" if stage == "dense" else "original_nodes") + "_containment")
                    / "summary.json"
                )
                assert inc["passed"] and inc["identity"]["query_sha256"] == s["query_sha256"]
            else:
                assert s["query_sha256"] == traces[task, stage]
            if stage == "dense":
                assert np.array_equal(a["q"][a["node"]], x["q"]), task
            item[stage + "_query_sha256"] = s["query_sha256"]
        results.append(item)
        queue.append(
            dict(
                task=task,
                reference=r["dense_reference"],
                reference_sha256=sha(f),
                output=str((NEW / "baseline" / task).relative_to(ROOT)),
                capture_stride=0,
            )
        )
    assert len(queue) == 142
    write(NEW / "baseline_provenance.json", results)
    write(NEW / "baseline_queue.json", dict(tasks=queue, complete=True))
    print("Verified", len(queue), sum(x["states"] for x in results))


if __name__ == "__main__":
    main()
