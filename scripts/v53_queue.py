"""Commit simulation requests only for commands that passed independent verification."""

import argparse
import time

from v5_common import ROOT, read, sha, write

OUT = ROOT / "results/v53"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--shards", type=int, default=4)
    p.add_argument("--cad", action="store_true")
    p.add_argument("--roll", action="store_true")
    p.add_argument("--uniform", action="store_true")
    p.add_argument(
        "--include-uniform",
        action="store_true",
        help="Feed both arm studies to the active roll replay session",
    )
    a = p.parse_args()
    if a.include_uniform and not a.roll:
        p.error("--include-uniform requires --roll")
    OUT = ROOT / "results/v53" / ("uniform" if a.uniform else "roll" if a.roll else "cad" if a.cad else "")
    previous = None
    while True:
        done = all((OUT / f"verified_shard_{i}.json").exists() for i in range(a.shards))
        tasks = []
        for f in sorted((OUT / "validation").glob("*/*/verified.json")):
            r = read(f)
            if not r["passed"]:
                continue
            assert sha(ROOT / r["command"]) == r["command_sha256"]
            tasks.append(
                dict(
                    task=r["config"] + "__" + r["task"],
                    reference=r["command"],
                    reference_sha256=r["command_sha256"],
                    output=str((f.parent / "isaac").relative_to(ROOT)),
                    capture_stride=0,
                )
            )
        if a.include_uniform:
            extra = read(ROOT / "results/v53/uniform/queue.json")
            done = done and extra["complete"]
            tasks.extend(extra["tasks"])
            assert len(set(r["task"] for r in tasks)) == len(tasks)
        if done or previous != tasks:
            write(OUT / "queue.json", dict(tasks=tasks, complete=done))
            print(len(tasks), done, flush=True)
            previous = tasks
        if done:
            break
        time.sleep(4)


if __name__ == "__main__":
    main()
