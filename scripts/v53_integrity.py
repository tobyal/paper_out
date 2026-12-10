"""Reconcile all 162 common-model commands against FCL queries, original targets, and Isaac measurements."""

from collections import Counter

import numpy as np
from v5_common import ROOT, load, population, read, sha, write
from v51_rail_probe import solutions
from v53_results import OUT, PUB, table

from industrial_cppflow.geometry import angular_distance, pose_matrix, tool_poses
from industrial_cppflow.robot import SerialRobot


def main():
    report = read(PUB / "summary.json")
    assert report["complete"]
    manifest = {row["task"]: row for row in population()}
    rows = [r for r in table(PUB / "all_configurations.csv") if r["campaign"] == "uniform_standoff"]
    assert len(rows) == len(manifest) == 162 and {r["task"] for r in rows} == set(manifest)
    assert len(table(PUB / "all_configurations.csv")) == 5 * 162
    paired = {r["task"]: r for r in table(PUB / "simulated_baseline.csv")}
    assert len(paired) == 142
    model = SerialRobot(ROOT / "assets/assumption_robot/robot.urdf")
    base = OUT / "uniform"
    configs = read(base / "design.json")["configurations"]
    groups = Counter()
    projections = []
    states = nodes = checked = 0
    ledger = {}
    checkpoint_digest = sha(ROOT / "checkpoints/abb_v2_capacity12_100k_seed0/best_weights.pkl")
    for session in [
        "baseline_isaac",
        "sensitivity_isaac",
        "cad/isaac_session",
        "roll/isaac_session",
        "uniform/isaac_session",
    ]:
        path = OUT / session / "ledger.json"
        if not path.is_file():
            continue
        for entry in read(path):
            assert entry["task"] not in ledger
            ledger[entry["task"]] = entry
    for row in rows:
        t = row["task"]
        k = row["config"]
        assert k == "common_" + row["tool"] and ((t in paired) == (row["prior"] == "True"))
        plan = base / "plan" / k / t
        verify = base / "validation" / k / t
        flow = read(plan / "flow.json")
        source = manifest[t]
        assert sha(ROOT / source["target"]) == source["target_sha256"] == flow["task_sha256"]
        assert flow["weights"] == checkpoint_digest
        assert (flow["seed"], flow["k"], flow["pose_steps"]) == (1, 64, 40)
        original = load(ROOT / source["target"])
        T = np.array(configs[k])
        expected = tool_poses(original["target"], original["T_F_TCP"])
        if row["flow_failure"] == "fixed_rail_projection":
            limits = model.limits.copy()
            limits[0] = original["rail_limits_m"]
            q = load(plan / "dp.npz")["q"]
            off = np.linalg.inv(T) @ np.linalg.inv(model.joints[-1][2])
            counts = [len(solutions(pose_matrix(p) @ off, [s[0]], limits)) for p, s in zip(expected, q)]
            assert 0 in counts
            projections.append(dict(task=t, branches=counts))
        if row["passed"] != "True":
            continue
        entry = ledger[k + "__" + t]
        assert entry["status"] == "PASSED" and entry["measurement_sha256"] == row["measurement_sha256"]
        assert sha(plan / "command.npz") == entry["reference_sha256"] == row["reference_sha256"]
        cmd = load(plan / "command.npz")
        idx = cmd["node_indices"]
        assert np.array_equal(cmd["T_F_TCP"], T)
        assert idx[0] == 0 and idx[-1] == len(cmd["q"]) - 1 and np.all(np.diff(idx) > 0)
        assert len(idx) == len(expected)
        recovered = cmd["nominal_tcp_target"][idx]
        assert np.max(np.linalg.norm(recovered[:, :3] - expected[:, :3], axis=1)) < 1e-10
        assert np.max(angular_distance(recovered[:, 3:], expected[:, 3:])) < 1e-7
        for tag, command in [("coarse", cmd["q"][idx]), ("dense", cmd["q"])]:
            queries = load(verify / tag / "queries.npz")
            assert np.array_equal(queries["q"][queries["node"]], command)
            assert not queries["intersection"].any()
            audit = read(verify / tag / "summary.json")
            assert audit["unresolved_leaves"] == 0
            for part in ("source", "lod", "self"):
                assert audit["results"][part]["interval_lower_mm"] > (0 if part == "self" else 20)
            checked += len(queries["q"])
        groups[row["gun_decision"]] += 1
        states += len(cmd["q"])
        nodes += len(idx)
    private = read(OUT / "final_selection.json")
    assert private["model"] == report["selected"]
    selected = {x["task"]: x["reference_sha256"] for x in private["selected"]}
    public = {
        x["task"]: x["reference_sha256"] for x in table(PUB / "task_results.csv") if x["passed"] == "True"
    }
    assert selected == public
    evidence = dict(
        tasks=len(rows),
        replayed=sum(groups.values()),
        gun_decision=dict(groups),
        states=states,
        audited_reference_nodes=nodes,
        fcl_queries=checked,
        failed_projection_branches=projections,
        distinct_replays=len(ledger),
        replay_status=dict(Counter(x["status"] for x in ledger.values())),
        selected=report["selected"],
        historical_files=report["private_archive_v52_verified"],
    )
    write(PUB / "verification.json", evidence)
    print(evidence)


if __name__ == "__main__":
    main()
