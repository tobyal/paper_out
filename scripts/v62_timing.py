"""Per-process timing journal for the unchanged industrial planning pipeline."""
from functools import wraps
import json
import os
from pathlib import Path
import time


_directory = os.getenv("V62_TRACE")
START_NS = int(os.environ["V62_START_NS"]) if _directory else None
START_MONO_NS = int(os.environ["V62_START_MONO_NS"]) if _directory else None
_records = []
_pid = os.getpid()


def enabled():
    return _directory is not None


def stage_for(source, mode):
    if source == "analytic":
        return "2"
    if source == "core":
        return "1.3"
    return "3" if mode in ("catalog180", "fixed180") else "4"


def clock():
    return time.time_ns(), time.monotonic_ns()


def _process():
    global _pid
    pid = os.getpid()
    if _pid != pid:
        _records.clear()
        _pid = pid
    return pid


class Span:
    def __init__(self, task, stage, module, *, role="compute", queued=None, **inputs):
        self.task = task
        self.stage = stage
        self.module = module
        self.role = role
        self.queued = queued
        self.inputs = inputs
        self.outputs = {}
        self.status = "completed"
        self.start = clock() if enabled() else None

    def __bool__(self):
        return self.start is not None

    def result(self, passed, **outputs):
        self.status = "passed" if passed else "rejected"
        self.outputs = outputs

    def __enter__(self):
        return self

    def __exit__(self, typ, exc, tb):
        if typ is not None:
            self.status = "error"
            self.outputs["error_type"] = typ.__name__
        self.finish()

    def finish(self, at=None):
        if not self:
            return
        end = at or clock()
        pid = _process()
        start_epoch, start_mono = self.start
        end_epoch, end_mono = end
        row = dict(task=self.task, stage=self.stage, module=self.module, role=self.role,
                   pid=pid, start_epoch_ns=start_epoch, end_epoch_ns=end_epoch,
                   start_rel_ns=start_mono - START_MONO_NS,
                   end_rel_ns=end_mono - START_MONO_NS,
                   elapsed_ns=end_mono - start_mono, status=self.status,
                   inputs=self.inputs, outputs=self.outputs)
        if self.queued is not None:
            row["queued_rel_ns"] = int(self.queued) - START_MONO_NS
            row["queue_ns"] = start_mono - int(self.queued)
        _records.append(row)
        self.start = None


def mark(task, stage, module, *, at=None, passed=True, **outputs):
    if enabled():
        event = Span(task, stage, module, role="marker")
        event.start = at or event.start
        event.result(passed, **outputs)
        event.finish(event.start)


def flush():
    if not enabled():
        return
    pid = _process()
    if _records:
        path = Path(_directory)
        path.mkdir(parents=True, exist_ok=True)
        with (path / f"{pid}.jsonl").open("a", encoding="utf-8") as out:
            out.writelines(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n"
                           for row in _records)
        _records.clear()


def journaled(fn):
    @wraps(fn)
    def call(*args, **kwargs):
        try:
            return fn(*args, **kwargs)
        finally:
            flush()
    return call
