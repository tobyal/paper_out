"""Verify saved FK evidence against V3 and rebuild the Fig. 4a data."""
import csv
import hashlib
import numpy as np

from industrial_cppflow.geometry import angular_distance
from sec43_experiment import (ROOT, INIT, WEIGHTS, OLD, OUT, PUBLIC, FK, KS, check, read, write, sha)
from v6_common import table


def csvrows(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def saved_metrics(folder):
    obj = read(folder / "metrics.json")
    assert obj["status"] == "PASSED" and len(obj["results"]) == 9
    return {(x["method"], x["K"]): x for x in obj["results"]}


def test_split(cfg):
    data = np.load(cfg["test_data"])
    train = np.load(WEIGHTS / "dataset.npz")
    for kind in ("q", "y"):
        test = data[kind + "_test"]
        assert len(set(map(tuple, test))) == len(test) == 1000
        for split in ("train", "val", "test"):
            assert set(map(tuple, test)).isdisjoint(map(tuple, train[kind+"_"+split]))
    return data["y_test"]


def archive(path, k, targets, limits, row=None):
    with np.load(path) as d:
        assert np.array_equal(d["target"], targets)
        q, fk, pos, rot, good = (d[key] for key in ("q", "fk", "pos_err_mm", "rot_err_deg", "valid"))
    assert q.shape == fk.shape == (1000*k, 7)
    assert np.isfinite(q).all() and np.isfinite(fk).all()
    ref = np.repeat(targets, k, axis=0)
    np.testing.assert_allclose(pos, np.linalg.norm(fk[:, :3]-ref[:, :3], axis=1)*1000, atol=1e-9)
    np.testing.assert_allclose(rot, np.rad2deg(angular_distance(fk[:, 3:], ref[:, 3:])), atol=1e-9)
    bounded = ((q >= limits[:, 0]) & (q <= limits[:, 1])).all(1)
    assert np.array_equal(good, bounded & (pos <= .1) & (rot <= .1))
    counts = good.reshape((1000, k)).sum(axis=1)
    if row is not None:
        assert row["target_success_count"] == int((counts > 0).sum())
        for a, b in [(row["position_mean_mm"], pos.mean()), (row["rotation_mean_deg"], rot.mean()),
                     (row["candidate_valid_rate"], good.mean())]:
            assert abs(a-b) < 1e-9
    return counts, dict(position_mean_mm=pos.mean(), orientation_mean_deg=rot.mean(),
                        position_p95_mm=np.percentile(pos, 95), orientation_p95_deg=np.percentile(rot, 95),
                        limit_violations=int((~bounded).sum()), valid_count=int(good.sum()),
                        successes=int((counts > 0).sum()), sha256=sha(path))


def main():
    cfg = check()
    test = test_split(cfg)
    now = read(FK / "config.json")
    for key in ("dataset_sha256", "urdf_sha256", "training_dataset_sha256", "source_hash",
                "seed", "steps", "refinement_batch_size", "clamp_inset", "ks", "count"):
        assert cfg[key] == now[key]
    assert now["weights_sha256"] == sha(INIT / "best_weights.pkl") != cfg["weights_sha256"]
    for name in ("robot", "learning", "evaluation", "geometry", "quaternion_checks"):
        path = f"src/industrial_cppflow/{name}.py"
        assert sha(ROOT/path) == sha(ROOT/"results/v3/code_fast"/path), path
    old, new = saved_metrics(OLD), saved_metrics(FK)
    summary = ROOT / "results/aggregate/v3/fresh_evaluation_summary.json"
    saved = {(x["method"], x["K"]): x for x in read(summary)["results"] if x["model"] == "v2_20k"}
    assert old.keys() == saved.keys()
    for key, metrics in old.items():
        assert all(saved[key][col] == v for col, v in metrics.items())
    logs = csvrows(WEIGHTS / "loss.csv")
    best = min(logs, key=lambda row: float(row["validation_nll"]))
    assert float(best["validation_nll"]) == read(WEIGHTS/"status.json")["best_validation_nll"]
    lim = np.asarray(read(OUT / "limits.json"))
    uniform = OUT / "uniform_timing"
    replay = {x["K"]: x for x in read(uniform / "replay.json")}
    rows, target_counts, pairs, tails = [], [], [], []
    for k in KS:
        by_model = {}
        for label, folder, base in [("Uniform", OLD, "uniform"), ("Untrained", FK, "IKFlow"),
                                    ("Ours", OLD, "IKFlow")]:
            is_uniform = base == "uniform"
            post = base + "_pose_LM"
            result = (new if folder == FK else old)[post, k]
            rawfile = (uniform if is_uniform else folder) / f"{base}_raw_K{k}.npz"
            postfile = folder / f"{post}_K{k}.npz"
            _, pre = archive(rawfile, k, test, lim, None if is_uniform else
                             (new if folder == FK else old)[base+"_raw", k])
            counts, end = archive(postfile, k, test, lim, result)
            if is_uniform:
                assert sha(postfile) == sha(FK/postfile.name)
                seed = hashlib.sha256(np.load(rawfile)["q"].tobytes()).hexdigest()
                assert seed == result["initial_seed_sha256"] == replay[k]["initial_seed_sha256"]
            with np.load(rawfile) as raw, np.load(postfile) as post_data:
                a, b = raw["pos_err_mm"], post_data["pos_err_mm"]
                tails.append(dict(method=label, K=k, candidates=len(a), position_improved=int((b<a).sum()),
                                  pre_median_mm=float(np.median(a)), post_median_mm=float(np.median(b)),
                                  pre_p99_mm=float(np.percentile(a, 99)), post_p99_mm=float(np.percentile(b, 99)),
                                  pre_ge_500mm=int((a>=500).sum()), post_ge_500mm=int((b>=500).sum()),
                                  post_error_share_ge_500mm=float(b[b>=500].sum()/b.sum())))
            by_model[label] = counts
            rows.append(dict(method=label, K=k, targets=len(test), candidates=1000*k,
                             solved=end["successes"], success_rate=end["successes"]/1000,
                             valid=end["valid_count"], valid_rate=end["valid_count"]/(1000*k),
                             generation_s=replay[k]["generation_s"] if is_uniform else result["inference_seconds"],
                             lm_s=replay[k]["refinement_s"] if is_uniform else result["refinement_seconds"],
                             time_source="split_replay" if is_uniform else ("V3" if folder == OLD else "Section43"),
                             frozen_uniform_total_s=result.get("numerical_seconds"),
                             **{"pre_"+z: v for z, v in pre.items()},
                             **{"post_"+z: v for z, v in end.items() if z not in ("valid_count", "successes")}))
        for i in range(1000):
            target_counts.append(dict(K=k, fk_index=i, **{name: int(v[i]) for name, v in by_model.items()}))
        a = by_model["Ours"]
        for label in ("Uniform", "Untrained"):
            b = by_model[label]
            pairs.append(dict(K=k, reference=label, both=int(((a>0)&(b>0)).sum()),
                              trained_only=int(((a>0)&(b==0)).sum()), reference_only=int(((a==0)&(b>0)).sum()),
                              neither=int(((a==0)&(b==0)).sum()), more_valid=int((a>b).sum()),
                              same_valid=int((a==b).sum()), fewer_valid=int((a<b).sum())))
    table(PUBLIC / "fig04a_fk.csv", rows)
    table(PUBLIC / "fk_target_counts.csv", target_counts)
    table(PUBLIC / "fk_paired.csv", pairs)
    table(PUBLIC / "fk_error_tails.csv", tails)
    table(PUBLIC / "uniform_timing_replay.csv", list(replay.values()))
    write(PUBLIC / "fk_audit.json", dict(checked_archives=18, unique_targets=1000,
          train_val_test_overlap_exact_q_or_y=0, training_log_sha256=sha(WEIGHTS/"loss.csv"),
          step_of_lowest_recorded_validation_nll=int(best["step"]), v3_summary_sha256=sha(summary),
          uniform_seeds_verified=True, v3_aggregate_matches=True, thresholds_mm_deg=[.1,.1]))
    print("Verified 18 arrays, 9 method/K cells, 3000 paired target rows.")


if __name__ == "__main__":
    main()
