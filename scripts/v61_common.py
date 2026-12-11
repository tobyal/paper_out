"""Inputs, atomic stage boundaries, and timing for the automatic V6.1 run."""
import os
import re
import time
from contextlib import contextmanager

import numpy as np

from v5_common import ROOT, load, read, sha, write
from v6_common import URDF, V54, WEIGHTS
from v62_timing import clock, enabled, flush, mark, stage_for

OUT = (ROOT / os.getenv("V61_OUTPUT", "results/v61")).resolve()
GEOMETRY = ROOT / "results/v42/geometry/manifest.json"
GUN = V54 / "isaac_gun.npz"
MODELS = ROOT / "results/v53/uniform/design.json"
MANIFEST = ROOT / os.getenv("V61_INPUT_MANIFEST", "results/v5/manifest.json")
MODES = ("catalog180", "fixed180", "variable", "tilt15", "tilt20")

# Empty higher-level candidate sets escalate automatically. These are budgets
# within the existing nominal tolerance and process windows.
POLICY = dict(seed=1, initial=64, generated=175, augment_seconds=50.0,
              arm_audit_seconds=1800.0, arm_audit_queries=12000,
              process_direct_evaluations=440)


def rel(path):
    return path.resolve().relative_to(ROOT).as_posix()


def inputs():
    rows = [{k: row[k] for k in ("task", "target", "target_sha256")} for row in read(MANIFEST)["tasks"]]
    rows.sort(key=lambda r: r["task"])
    if (len({r["task"] for r in rows}) != len(rows) or not rows
            or any(not re.fullmatch(r"[A-Za-z0-9_]+", r["task"]) for r in rows)):
        raise ValueError("Task IDs must be unique and the input manifest nonempty")
    return rows


def configuration():
    prefix = "v62" if enabled() else "v61"
    if OUT.parent != ROOT / "results" or not OUT.name.startswith(prefix):
        raise ValueError(f"{prefix} requires a separate results directory")
    design = read(MODELS)
    tools = {}
    for name in ("0", "45", "75"):
        frame = np.array(design["configurations"]["common_" + name])
        frame[:3, 3] += (180 - design["chosen"]["offset_mm"]) * .001 * frame[:3, 2]
        tools[name] = frame.tolist()
    files = (MANIFEST, URDF, MODELS, GUN, GEOMETRY, WEIGHTS / "best_weights.pkl")
    config = dict(files={rel(f): sha(f) for f in files}, tools=tools, policy=POLICY,
                  tasks=inputs(), margin_mm=20.0, tcp_position_mm=.1, tcp_rotation_deg=.1)
    f = OUT / "input.json"
    if f.exists():
        if read(f) != config:
            raise ValueError("Input or policy changed. Use a fresh V61_OUTPUT.")
    else:
        write(f, config)
    return config


def request(folder, target, command, source, mode, stats):
    folder.mkdir(parents=True, exist_ok=True)
    f = folder / "command.npz"
    np.savez_compressed(f, **command)
    item = dict(task=target.task, key=folder.name, command=rel(f), command_sha256=sha(f),
                originating_target_sha256=target.row["target_sha256"], source=source,
                mode=mode, stats=stats, submitted_at=time.time())
    if enabled():
        stamp = clock()
        item["submitted_mono_ns"] = stamp[1]
        mark(target.task, stage_for(source, mode), "command_submitted", at=stamp,
             key=folder.name, source=source, mode=mode, sha256=item["command_sha256"],
             paths=1, states=len(command["q"]))
    write(folder / "request.json", item)
    if enabled():
        flush()
    return item


def task_dir(task):
    return OUT / "tasks" / task


@contextmanager
def timed(stages, name):
    start = time.perf_counter()
    try:
        yield
    finally:
        stages[name] = stages.get(name, 0.0) + time.perf_counter() - start


def evidence(record):
    path = ROOT / record["command"]
    if not path.resolve().is_relative_to(OUT / "tasks") or sha(path) != record["command_sha256"]:
        raise ValueError("Command is outside this run or has changed")
    return load(path)
