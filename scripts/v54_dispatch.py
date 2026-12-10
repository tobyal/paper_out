"""Feed audited V5.4 command sequences to the actual USD replay worker."""

import time

from v5_common import ROOT, read, write
from v54_geometry import OUT
from v54_replay_assets import REPRESENTATIVES, task


def main():
    previous = None
    while True:
        queue = []
        for root, label in [(OUT, "expanded"), (OUT / "nominal", "nominal")]:
            for p in sorted((root / "verified").glob("*/*/result.json")):
                r = read(p)
                if r["reused_arm"] or not r["body_pass"]:
                    continue
                t, key = r["task"], r["key"]
                ref = ROOT / r["command"]
                dest = OUT / "isaac" / label / t / key
                capture = t in REPRESENTATIVES and (r["kind"] == "strict" or r["gun_margin_pass"])
                entry = task(label + "__" + t + "__" + key, ref, dest, capture)
                assert entry["reference_sha256"] == r["digest"]
                queue.append(entry)
        done = (OUT / "verify_done.json").exists() and (OUT / "nominal/verify_done.json").exists()
        if done or queue != previous:
            write(OUT / "replay_queue.json", dict(tasks=queue, complete=done))
            previous = queue
            print(len(queue), done, flush=True)
        if done:
            break
        time.sleep(4)


if __name__ == "__main__":
    main()
