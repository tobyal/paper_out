"""Timing regressions independent of the industrial inputs and simulator."""
import importlib
import json
from pathlib import Path
import sys

import pytest


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


def test_interval_union_does_not_add_parallel_work(monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from v62_summarize import intervals

    items = [dict(start_rel_ns=a, end_rel_ns=b) for a, b in (
        (1_000_000_000, 4_000_000_000), (2_000_000_000, 3_000_000_000),
        (5_000_000_000, 6_000_000_000), (6_000_000_000, 7_000_000_000),
    )]
    assert intervals(items)==dict(first_start_s=1, last_end_s=7, span_s=6, active_union_s=5,max_overlap=2)


def test_journal_contains_clock_and_queue_boundaries(tmp_path,monkeypatch):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    monkeypatch.setenv("V62_TRACE",str(tmp_path))
    monkeypatch.setenv("V62_START_NS","1000")
    monkeypatch.setenv("V62_START_MONO_NS","2000")
    original=sys.modules.pop("v62_timing",None)
    try:
        tracer=importlib.import_module("v62_timing")
        stamps=iter(((1010,2010),(1030,2030)))
        monkeypatch.setattr(tracer,"clock",lambda:next(stamps))
        with tracer.Span("test","1.3","geometry_interval",queued=2003,states=5) as span:
            span.result(True,states=5)
        tracer.flush()
        [path]=tmp_path.glob("*.jsonl")
        row=json.loads(path.read_text())
        assert row["pid"]==int(path.stem)
        assert row["start_epoch_ns"]==1010 and row["end_epoch_ns"]==1030
        assert row["start_rel_ns"]==10 and row["queued_rel_ns"]==3
        assert row["queue_ns"]==7 and row["elapsed_ns"]==20
        assert row["status"]=="passed" and row["outputs"]=={"states":5}
    finally:
        sys.modules.pop("v62_timing",None)
        if original is not None:
            sys.modules["v62_timing"]=original


@pytest.mark.parametrize("source,mode,phase",[
    ("core","strict","1.3"),("analytic","strict","2"),
    ("process_analytic","catalog180","3"),("process_flow","tilt20","4"),
])
def test_solution_source_classification(monkeypatch, source, mode, phase):
    monkeypatch.syspath_prepend(str(SCRIPTS))
    from v62_timing import stage_for

    assert stage_for(source,mode)==phase
