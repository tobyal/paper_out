"""Persist the terminal boxes of the two decisive fixed-180 collision exclusions."""

import argparse
import multiprocessing as mp

import numpy as np
import v55_search
from v5_common import load, sha, write
from v55_clearance import SearchMeshes
from v55_model import HARD, OUT, Process, row_data


def run(t):
    root = OUT / ("tolerance_terminal_proof" if with_tolerance else "terminal_proof")
    error = 0.1 if with_tolerance else 0.0
    r = v55_search.certify(
        ("fixed180", t, 15, 6500), destination=root, position_slack_mm=error, orientation_slack_deg=error
    )
    f = root / "fixed180" / t / "15.npz"
    proof = load(f)
    assert r["box_evidence_sha256"] == sha(f)
    assert r["certified_below_20"] and len(proof["lo"]) == 0
    lo = proof["resolved_lo"]
    hi = proof["resolved_hi"]
    outside = proof["outside_disk"]
    min_tilt = np.linalg.norm(np.maximum(lo[:, 2:], np.minimum(0.0, hi[:, 2:])), axis=1)
    assert all(min_tilt[outside] > 10.0)
    assert (proof["resolved_upper"][~outside] < 0.020).all()
    assert min(lo[:, 1]) == -180 and max(hi[:, 1]) == 180
    assert np.allclose(((hi - lo)[:, 1:] / [360.0, 20.0, 20.0]).prod(1).sum(), 1.0, rtol=0, atol=1e-10)
    return r


def main():
    global with_tolerance
    parser = argparse.ArgumentParser()
    parser.add_argument("--with-tolerance", action="store_true")
    with_tolerance = parser.parse_args().with_tolerance
    v55_search.processes = {t: Process(t, row_data(t)[1]) for t in HARD}
    v55_search.geo = SearchMeshes(list(v55_search.processes.values()), parts=("doors",))
    with mp.get_context("fork").Pool(2) as pool:
        result = pool.map(run, HARD)
    filename = "tolerance_terminal_proof_done.json" if with_tolerance else "terminal_proof_done.json"
    write(OUT / filename, dict(passed=True, records=result))
    print(result, flush=True)


if __name__ == "__main__":
    main()
