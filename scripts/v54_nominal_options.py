"""Rebind the existing 80 mm per-node spin screening into joint-planner candidates."""

import numpy as np
from v5_common import read
from v54_geometry import OUT, history, original
from v54_pose import frames
from v54_screen import config


def main():
    entries = history()
    for t in entries:
        measured = [read(p) for p in sorted((OUT / "sensitivity" / t).glob("80_*.json"))]
        if not measured:
            continue
        measured.insert(0, read(OUT / "fixed" / t / "80_0_0_0.json"))
        vals = np.array([r["node_minima_mm"] for r in measured])
        # Keep meaningful window-level candidates or a possible configuration at every node.
        if not np.all(vals.max(0) > 1.0):
            continue
        entry = entries[t]
        cmd = original(entry)
        refs = cmd["nominal_tcp_target"][cmd["node_indices"]]
        s = np.array([(r["spin_deg"], 0.0, 0.0) for r in measured])
        dest = OUT / "options" / t / (config([80]) + "_spin.npz")
        dest.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            dest,
            frames=np.array([frames(refs, tr) for tr in s]),
            distances_mm=vals,
            parameters=s,
            source_sha256=entry["reference_sha256"],
        )
        print(t, len(s), flush=True)


if __name__ == "__main__":
    main()
