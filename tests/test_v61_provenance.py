"""Guard the input and final-command boundaries of the fresh calculation."""
import importlib
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


@pytest.fixture
def run(tmp_path, monkeypatch):
    scripts = Path(__file__).resolve().parents[1] / "scripts"
    monkeypatch.setattr(sys, "path", [str(scripts), *sys.path])
    module = importlib.import_module("v61_common")
    monkeypatch.setattr(module, "ROOT", tmp_path)
    monkeypatch.setattr(module, "OUT", tmp_path / "results/v61_test")
    return module


def test_population_drops_historical_artifact_fields(run, tmp_path, monkeypatch):
    manifest = tmp_path / "manifest.json"
    monkeypatch.setattr(run, "MANIFEST", manifest)
    current = dict(task="window_1", target="targets/raw.npz", target_sha256="input-digest")
    run.write(manifest, dict(tasks=[dict(current, initial_path="results/v6/window_1.npz")]))
    assert run.inputs() == [current]


def test_sealed_command_binds_fresh_output_root_and_digest(run, tmp_path):
    target = SimpleNamespace(task="window_1", row=dict(target_sha256="input-digest"))
    result = run.request(run.task_dir(target.task) / "core", target,
                         dict(q=np.zeros((2, 7))), "core", "strict", {})
    assert run.evidence(result)["q"].shape == (2, 7)
    previous = tmp_path / "results/v6/window_1.npz"
    previous.parent.mkdir(parents=True)
    np.savez(previous, q=np.zeros((2, 7)))
    with pytest.raises(ValueError):
        run.evidence(dict(result, command=run.rel(previous), command_sha256=run.sha(previous)))
    with pytest.raises(ValueError):
        run.evidence(dict(result, command_sha256="stale"))
