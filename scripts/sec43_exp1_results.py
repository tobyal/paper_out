"""Audit the three FK controls using saved candidate arrays, without running training or planning."""
import csv
import io
import json
import numpy as np

from industrial_cppflow.robot import SerialRobot
from sec43_experiment import FK, INIT, KS, OLD, OUT, PUBLIC, ROOT, URDF, WEIGHTS, read, sha
from sec43_fk import archive, csvrows, saved_metrics, test_split

NEW = ROOT/"results/sec43_exp1/untrained"
DEST = ROOT/"results/aggregate/sec43_exp1"


def save(path, body):
    if path.exists():
        assert path.read_bytes() == body.encode(), f"Output differs, preserving {path}"
    else:
        path.write_bytes(body.encode())


def table(name, rows):
    stream = io.StringIO()
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    save(DEST/name, stream.getvalue())


def main():
    v3 = read(OLD/"config.json")
    cfg = read(NEW/"config.json")
    initial = read(INIT/"weights_manifest.json")
    trained = read(WEIGHTS/"weights_manifest.json")
    config = read(WEIGHTS/"manifest.json")
    assert config["network"] == initial["network"] == trained["network"]
    assert config["seed"] == initial["seed"] == initial["steps"] == initial["training_examples_seen"] == 0
    assert initial["two_initializations_identical"] and initial["strict_state_dict_load"]
    assert trained["weights_sha256"] == v3["weights_sha256"] == sha(WEIGHTS/"best_weights.pkl")
    assert initial["weights_sha256"] == cfg["weights_sha256"] == sha(INIT/"best_weights.pkl")
    assert initial["weights_sha256"] != trained["weights_sha256"]
    assert cfg["source_hash"] == sha(ROOT/"scripts/evaluate_ikflow.py")
    assert cfg["urdf_sha256"] == sha(URDF) == initial["urdf_sha256"] == trained["urdf_sha256"]
    assert cfg["training_dataset_sha256"] == sha(WEIGHTS/"dataset.npz")
    assert cfg["dataset_sha256"] == sha(ROOT/cfg["test_data"]) == read(ROOT/"results/v3/fresh_fk_confirmation_20261129.json")["sha256"]
    for key in ("count","ks","seed","steps","refinement_batch_size","clamp_inset","test_data",
                "dataset_sha256","source_hash","urdf_sha256","training_dataset_sha256"):
        assert cfg[key] == v3[key] == read(FK/"config.json")[key], key
    assert (cfg["count"],cfg["ks"],cfg["steps"],cfg["seed"],cfg["clamp_inset"]) == (1000,[1,10,175],15,20261127,1e-6)
    targets = test_split(v3)
    limits = SerialRobot(URDF).limits
    np.testing.assert_allclose(limits, np.array(read(OUT/"limits.json")), rtol=0, atol=1e-12)
    archived = {(r["method"],int(r["K"])):r for r in csvrows(PUBLIC/"fig04a_fk.csv")}
    v3_rows = saved_metrics(OLD)
    fresh = saved_metrics(NEW)
    metrics, counts, comparisons, evidence = [], [], [], []
    for k in KS:
        for name in ("IKFlow_raw","IKFlow_pose_LM"):
            filename = f"{name}_K{k}.npz"
            with np.load(FK/filename) as prev, np.load(NEW/filename) as curr:
                assert set(prev.files) == set(curr.files)
                assert all(np.array_equal(prev[z],curr[z]) for z in prev.files), filename
        group = {}
        for label, folder, method in [("Numerical", OLD, "uniform_pose_LM"),
                                      ("Untrained", NEW, "IKFlow_pose_LM"),
                                      ("Ours", OLD, "IKFlow_pose_LM")]:
            record = (v3_rows if folder == OLD else fresh)[method,k]
            path = folder/f"{method}_K{k}.npz"
            if label=="Numerical":
                assert record["initial_seed_sha256"] == fresh[method,k]["initial_seed_sha256"]
                assert path.samefile(NEW/path.name) or sha(path)==sha(NEW/path.name)
            c, checked = archive(path, k, targets, limits, record)
            group[label] = c
            previous = archived["Uniform" if label=="Numerical" else label,k]
            assert int(previous["valid"]) == c.sum() and int(previous["solved"]) == (c>0).sum()
            if folder==OLD:
                assert previous["post_sha256"] == checked["sha256"]
            solved, valid = int((c>0).sum()), int(c.sum())
            metrics.append(dict(K=k, method=label, targets=len(c), solved_targets=solved,
                target_success_pct=f"{100*solved/len(c):.6f}", candidates=len(c)*k,
                valid_candidates=valid, candidate_valid_pct=f"{100*valid/(len(c)*k):.6f}",
                mean_valid_per_target=f"{valid/len(c):.3f}", source="V3" if folder==OLD else "sec43_exp1"))
            evidence.append(dict(K=k, method=label, source=str(path.relative_to(ROOT)), sha256=checked["sha256"]))
        for i in range(len(targets)):
            counts.append(dict(K=k, target_index=i, **{m:int(v[i]) for m,v in group.items()}))
        for name in ("Numerical","Untrained"):
            a, b = group["Ours"], group[name]
            comparisons.append(dict(K=k, reference=name, more=int((a>b).sum()), equal=int((a==b).sum()),
                fewer=int((a<b).sum()), additional_valid=int(a.sum()-b.sum()),
                additional_solved=int((a>0).sum()-(b>0).sum()),
                gain_valid_pp=f"{100*(a-b).mean()/k:.6f}"))
    DEST.mkdir(parents=True,exist_ok=True)
    table("training_effectiveness.csv", metrics)
    table("valid_counts_by_target.csv", counts)
    table("paired_candidate_gains.csv", comparisons)
    info = dict(evaluator="scripts/evaluate_ikflow.py", source_sha256=cfg["source_hash"],
                fk_test=cfg["test_data"], fk_sha256=cfg["dataset_sha256"], distinct_targets=1000,
                exact_overlap_with_original_splits=0, test_draw_seed=20261129, evaluation_seed=cfg["seed"],
                K=KS, steps=15, position_mm=.1, angle_deg=.1, check_all_joint_limits=True,
                clamp_inset=cfg["clamp_inset"], refinement_batch_size=cfg["refinement_batch_size"],
                trained=WEIGHTS.name, trained_sha256=trained["weights_sha256"],
                original_training_manifest_sha256=sha(WEIGHTS/"manifest.json"),
                initial_source="Reconstructed from training configuration with seed 0. No saved step-zero snapshot.",
                initialization=initial, repeated_untrained_raw_and_post_arrays_identical=True, inputs=evidence)
    save(DEST/"provenance.json",json.dumps(info,indent=2,ensure_ascii=False)+"\n")
    print("PASS: 9 post-LM arrays, 1000 disjoint FK targets, 6 exact Untrained archive comparisons.")
    print((DEST/"training_effectiveness.csv").read_text())


if __name__=="__main__":
    main()
