"""Create verified private overlays without publishing industrial files."""

import argparse
import hashlib
import json
import shutil
import subprocess
import tarfile
from pathlib import Path


def digest(p):
    h = hashlib.sha256()
    with p.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


root = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("part", choices=["baseline", "experiments"])
    parser.add_argument("--restore", action="store_true")
    a = parser.parse_args()
    folder = root / "results/v53"
    base = root / "deliveries" / ("v53_" + a.part + "_20261210")
    arc = base.with_suffix(".tar.zst")
    index = base.with_suffix(".manifest.json")
    if not a.restore:
        files = {}
        for p in sorted(folder.rglob("*")):
            if not p.is_file():
                continue
            rel = p.relative_to(folder)
            if (
                rel.parts[0]
                in [
                    "baseline",
                    "baseline_isaac",
                    "baseline_isaac.log",
                    "baseline_queue.json",
                    "baseline_provenance.json",
                ]
            ) != (a.part == "baseline"):
                continue
            assert not p.is_symlink()
            files[p.relative_to(root).as_posix()] = digest(p)
        assert files
        with arc.open("wb") as out:
            z = subprocess.Popen(
                ["zstd", "-q", "-T3", "--long=27", "-5", "-c"], stdin=subprocess.PIPE, stdout=out
            )
            with tarfile.open(fileobj=z.stdin, mode="w|", bufsize=1 << 20) as tar:
                for name in files:
                    tar.add(root / name, arcname=name, recursive=False)
            z.stdin.close()
            assert z.wait() == 0
        index.write_text(
            json.dumps(dict(files=files, sha256=digest(arc), bytes=arc.stat().st_size), indent=2), "utf-8"
        )
    else:
        m = json.loads(index.read_text("utf-8"))
        assert digest(arc) == m["sha256"]
        files = m["files"]
        seen = set()
        proc = subprocess.Popen(["zstd", "-q", "-dc", "--long=27", str(arc)], stdout=subprocess.PIPE)
        with tarfile.open(fileobj=proc.stdout, mode="r|", bufsize=1 << 20) as tar:
            for mbr in tar:
                assert mbr.isfile() and mbr.name in files and mbr.name not in seen
                p = (root / mbr.name).resolve()
                assert p.is_relative_to(folder.resolve())
                if not p.exists():
                    p.parent.mkdir(parents=True, exist_ok=True)
                    with tar.extractfile(mbr) as src, p.open("xb") as dst:
                        shutil.copyfileobj(src, dst, 1 << 20)
                assert digest(p) == files[mbr.name], mbr.name
                seen.add(mbr.name)
        proc.stdout.read()
        assert proc.wait() == 0 and seen == set(files)
        base.with_suffix(".local_verification.json").write_text(
            json.dumps(dict(status="PASSED", files=len(seen), sha256=m["sha256"]), indent=2), "utf-8"
        )
    print(a.part, len(files), arc.stat().st_size)


if __name__ == "__main__":
    main()
