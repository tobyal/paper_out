"""Expose only nominal inputs and new outputs to one frozen V6.1 invocation."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
TARGET_KEYS = {
    "T_C_B0", "T_C_O", "T_F_TCP", "external_axis_m", "original_sample_indices",
    "rail_limits_m", "sample_mapping", "scope", "source_poses", "target", "task_id",
}


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def code_digests():
    raw = subprocess.check_output(
        ["git", "ls-files", "-z", "--", "scripts", "src", "tests"], cwd=ROOT
    )
    paths = {ROOT / os.fsdecode(p) for p in raw.split(b"\0") if p}
    paths.add(Path(__file__).resolve())
    return {p.relative_to(ROOT).as_posix(): digest(p) for p in sorted(paths) if p.is_file()}


def stage_inputs(tree, out, public):
    import numpy as np

    inputs = {}

    def install(path, value=None):
        source = ROOT / path
        dest = tree / Path(path).relative_to("results")
        if value is None:
            dest.parent.mkdir(parents=True, exist_ok=True)
            os.link(source.resolve(), dest)
        else:
            write(dest, value)
        inputs[path] = dict(runtime_sha256=digest(dest), source_sha256=digest(source),
                            filtered_metadata=value is not None)

    manifest = "results/v5/manifest.json"
    rows = [{k: row[k] for k in ("task", "target", "target_sha256")}
            for row in read(ROOT / manifest)["tasks"]]
    if len(rows) != 162 or len({r["task"] for r in rows}) != 162:
        raise ValueError("The reference manifest must contain the 162 unique tasks")
    install(manifest, {"tasks": rows})
    for row in rows:
        reference = Path(row["target"])
        parent = Path("results/industrial_nominal/targets/tool_offset_0.59") / row["task"]
        if reference.parent != parent or reference.suffix != ".npz":
            raise ValueError(f"Unexpected reference location for {row['task']}")
        with np.load(ROOT / reference) as data:
            if set(data.files) != TARGET_KEYS:
                raise ValueError(f"Unexpected reference arrays for {row['task']}")
        install(reference.as_posix())
        if inputs[reference.as_posix()]["runtime_sha256"] != row["target_sha256"]:
            raise ValueError(f"Reference hash changed for {row['task']}")

    design = "results/v53/uniform/design.json"
    model = read(ROOT / design)
    install(design, {"configurations": {k:v for k,v in model["configurations"].items()
                                       if k in ("common_0", "common_45", "common_75")},
                     "chosen": {"offset_mm": model["chosen"]["offset_mm"]}})
    registration = "results/v53/gun/registration.json"
    data = read(ROOT / registration)
    install(registration, {k:data[k] for k in ("sha256", "flange_to_cad")})
    mount = "results/v52/tool_evidence.json"
    install(mount, {"base_circles": read(ROOT / mount)["base_circles"]})
    for path in ("results/v54/isaac_gun.npz", "results/v55/isaac_gun.npz"):
        with np.load(ROOT / path) as data:
            if set(data.files) != {"registration", "vertices_m", "triangles", "source_sha256"}:
                raise ValueError(f"Unexpected gun asset arrays in {path}")
        install(path)
    for name in ("manifest.json", "frame.npz", "lower.npz", "doors.npz"):
        install(f"results/v42/geometry/{name}")
    topology = ["robot_base", *(f"link_{i}" for i in range(1, 7)), "frame", "lower", "doors"]
    for name in topology:
        install(f"results/paper_collision_audit_private/topology/{name}_regions.npz")
    for path in (out, public):
        (tree / path.relative_to(RESULTS)).mkdir(parents=True)
    (tree / ".isaac_replay.lock").touch()
    return inputs


def sandbox(tree, out, public):
    lock = RESULTS / ".isaac_replay.lock"
    lock.touch(exist_ok=True)
    args = ["bwrap", "--die-with-parent", "--bind", "/", "/",
            "--dev-bind", "/dev", "/dev", "--proc", "/proc", "--ro-bind", "/sys", "/sys",
            "--ro-bind", str(tree), str(RESULTS)]
    for path in (out, public, lock):
        args.extend(("--bind", str(path), str(path)))
    for name in ("scripts", "src", "tests", "external", "data", "assets", "checkpoints"):
        path = str(ROOT / name)
        args.extend(("--ro-bind", path, path))
    args.extend(("--tmpfs", str(ROOT / "deliveries"), "--chdir", str(ROOT),
                 "--setenv", "V61_OUTPUT", out.relative_to(ROOT).as_posix(),
                 "--unsetenv", "V61_INPUT_MANIFEST", "--setenv", "PYTHONDONTWRITEBYTECODE", "1"))
    return args


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="results/v61_clean")
    parser.add_argument("--tests", required=True, type=Path)
    args = parser.parse_args()
    out = (ROOT / args.output).resolve()
    if out.parent != RESULTS or not out.name.startswith("v61_clean"):
        raise ValueError("Use a new results/v61_clean output directory")
    public = RESULTS / "aggregate" / out.name
    if out.exists() or public.exists():
        raise FileExistsError("Cold runs require unused private and aggregate output paths")
    test_log = args.tests.read_text(encoding="utf-8")
    if " passed" not in test_log or " failed" in test_log:
        raise ValueError("Supply a successful full regression log")
    settings = {k:v for k,v in os.environ.items() if k.startswith("V61_") and k != "V61_INPUT_MANIFEST"}
    settings["V61_OUTPUT"] = args.output
    out.mkdir()
    public.mkdir()
    shutil.copyfile(args.tests, out / "regression.log")
    before = code_digests()
    with tempfile.TemporaryDirectory(prefix=".v61-cold-inputs-", dir=ROOT.parent) as directory:
        tree = Path(directory) / "results"
        approved = stage_inputs(tree, out, public)
        args_list = sandbox(tree, out, public)
        verification = [
            "test ! -e results/v54/mount_detail.json",
            "test ! -e results/v6/final_selection.json",
            "test ! -e results/v61/tasks",
            "test ! -e results/v55/final_selection.json",
            "test ! -e results/v5/initial",
            "test -z \"$(ls -A deliveries)\"",
            "test -f results/v55/isaac_gun.npz",
            "test -f results/v5/manifest.json",
        ]
        subprocess.run([*args_list, "bash", "-ec", "\n".join(verification)], check=True)
        write(out / "cold_start.json", dict(
            command=f"V61_OUTPUT={out.relative_to(ROOT)} bash scripts/v61_run.sh",
            git_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
            code_sha256=before, approved_results=approved, settings=settings,
            upstream=subprocess.check_output(["git", "submodule", "status"], cwd=ROOT, text=True).splitlines(),
            regression_sha256=digest(out / "regression.log"),
            isolation="Read-only allowlist for the results tree, opaque historical deliveries",
            checks=verification,
        ))
        print(f"Starting one isolated V6.1 invocation in {out.relative_to(ROOT)}", flush=True)
        with (out / "run.log").open("wb") as log:
            run = subprocess.run([*args_list, "bash", "scripts/v61_run.sh"], stdout=log, stderr=subprocess.STDOUT)
    unchanged = before == code_digests()
    write(out / "cold_end.json", dict(exit_code=run.returncode, code_unchanged=unchanged,
                                     aggregate_exists=(public / "summary.json").exists()))
    if not unchanged:
        raise RuntimeError("Source changed during the cold run")
    raise SystemExit(run.returncode)


if __name__ == "__main__":
    main()
