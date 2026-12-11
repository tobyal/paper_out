"""Run the timed planner once with V6.1's read-only input projection."""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time

from v61_cold_validate import ROOT, RESULTS, code_digests, digest, sandbox, stage_inputs, write
from v62_summarize import summarize


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="results/v62_clean")
    parser.add_argument("--tests", required=True, type=Path)
    args = parser.parse_args()
    out = (ROOT / args.output).resolve()
    if out.parent != RESULTS or not out.name.startswith("v62_clean"):
        raise ValueError("Use a new results/v62_clean output directory")
    aggregate = RESULTS / "aggregate" / out.name
    if out.exists() or aggregate.exists():
        raise FileExistsError("Both private and aggregate output directories must be unused")
    test_log = args.tests.read_text(encoding="utf-8")
    if not re.search(r"\b\d+ passed\b",test_log) or re.search(r"\b\d+ (failed|error)",test_log):
        raise ValueError("Supply a successful full regression log")
    out.mkdir()
    aggregate.mkdir()
    shutil.copyfile(args.tests, out / "regression.log")
    before = code_digests()
    command = ["bash", "scripts/v61_run.sh"]
    relative = out.relative_to(ROOT).as_posix()
    with tempfile.TemporaryDirectory(prefix=".v62-cold-inputs-", dir=ROOT.parent) as directory:
        tree = Path(directory) / "results"
        approved = stage_inputs(tree, out, aggregate)
        isolated = sandbox(tree, out, aggregate)
        checks = [
            "test ! -e results/v54/mount_detail.json",
            "test ! -e results/v6/final_selection.json",
            "test ! -e results/v61/tasks",
            "test ! -e results/v61_clean/tasks",
            "test ! -e results/v55/final_selection.json",
            "test ! -e results/v5/initial",
            'test -z "$(ls -A deliveries)"',
            "test -f results/v55/isaac_gun.npz",
            "test -f results/v5/manifest.json",
        ]
        subprocess.run([*isolated, "bash", "-ec", "\n".join(checks)], check=True)
        write(out / "cold_start.json", dict(
            command=f"V61_OUTPUT={relative} bash scripts/v61_run.sh",
            git_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT,text=True).strip(),
            code_sha256=before, approved_results=approved,
            upstream=subprocess.check_output(["git", "submodule", "status"],cwd=ROOT,text=True).splitlines(),
            regression_sha256=digest(out / "regression.log"), checks=checks,
            settings={k:v for k,v in os.environ.items()
                      if k.startswith("V61_") and k not in ("V61_OUTPUT", "V61_INPUT_MANIFEST")},
            isolation="V6.1 nominal input projection, frozen source and new output mounts",
        ))
        print(f"Starting one isolated V6.2 invocation in {relative}",flush=True)
        with (out / "run.log").open("wb") as log:
            started_epoch, started_mono = time.time_ns(), time.monotonic_ns()
            run = subprocess.run([*isolated, "--setenv", "V62_TRACE", str(out/"timing"),
                                  "--setenv", "V62_START_NS", str(started_epoch),
                                  "--setenv", "V62_START_MONO_NS", str(started_mono),
                                  *command],stdout=log,stderr=subprocess.STDOUT)
            returned_mono, returned_epoch = time.monotonic_ns(), time.time_ns()
    unchanged = before == code_digests()
    write(out / "cold_end.json", dict(
        exit_code=run.returncode, code_unchanged=unchanged,
        aggregate_exists=(aggregate / "summary.json").exists(),
        started_epoch_ns=started_epoch, started_mono_ns=started_mono,
        returned_epoch_ns=returned_epoch, returned_mono_ns=returned_mono,
    ))
    if not unchanged:
        raise RuntimeError("Source changed during the isolated run")
    if run.returncode:
        raise SystemExit(run.returncode)
    print(summarize(out),flush=True)


if __name__ == "__main__":
    main()
