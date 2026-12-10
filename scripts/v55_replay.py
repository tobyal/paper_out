"""Queue V5.4 controls and audited V5.5 candidates with the same mounted CAD."""

import argparse
import time
from shutil import copyfile

from v5_common import read, sha, write
from v54_replay_assets import task as replay_task
from v55_model import HARD, OUT, V54


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prepare", action="store_true")
    a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    archive = OUT / "isaac_gun.npz"
    source = V54 / "isaac_gun.npz"
    if not archive.exists():
        copyfile(source, archive)
    assert sha(archive) == sha(source)
    frozen = read(V54 / "selections.json")["expanded_process"]
    baseline = [
        replay_task("baseline__" + t, x["command"], OUT / "isaac/baseline" / t, t in HARD)
        for t, x in sorted(frozen.items())
    ]
    assert len(baseline) == 162
    for x in baseline:
        k = x["task"].split("__")[1]
        assert x["reference_sha256"] == frozen[k]["digest"]
    queue = OUT / "replay_queue.json"
    if a.prepare:
        if not queue.exists():
            write(queue, dict(tasks=baseline, complete=False))
        return
    prev = None
    while True:
        captures = baseline.copy()
        for f in sorted((OUT / "verification").glob("*/*/result.json")):
            x = read(f)
            if not x["arm_pass"]:
                continue
            t, k = x["task"], x["key"]
            entry = replay_task(k + "__" + t, x["command"], OUT / "isaac/candidate" / t / k, True)
            assert entry["reference_sha256"] == x["command_sha256"]
            captures.append(entry)
        done = (OUT / "verification_done.json").exists()
        if captures != prev or done:
            write(queue, dict(tasks=captures, complete=done))
            prev = captures
            print(len(captures), done, flush=True)
        if done:
            break
        time.sleep(3.0)


if __name__ == "__main__":
    main()
