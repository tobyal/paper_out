"""Compare the requested local directory, original ZIP and the V5.2 run by content."""

import argparse
import hashlib
import io
import json
import zipfile
from pathlib import Path


def digest(f):
    h = hashlib.sha256()
    for b in iter(lambda: f.read(1 << 20), b""):
        h.update(b)
    return h.hexdigest()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("directory", type=Path)
    p.add_argument("baseline", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    root = a.directory.absolute()
    parent = root.parent
    baseline = json.loads(a.baseline.read_text("utf-8"))
    old = {r["path"]: r["sha256"] for r in baseline["files"]}
    rows = []
    scene = []
    with zipfile.ZipFile(next(parent.glob("*.zip"))) as z:
        entries = {
            i.filename.split("/", 1)[1]: i
            for i in z.infolist()
            if i.filename.startswith(root.name + "/") and not i.is_dir()
        }
        assert (
            set(entries)
            == set(old)
            == {p.relative_to(root).as_posix() for p in root.rglob("*") if p.is_file()}
        )
        for name in sorted(entries):
            with (root / name).open("rb") as f, z.open(entries[name]) as g:
                x = digest(f)
                y = digest(g)
            rows.append(
                dict(
                    file=name,
                    bytes=entries[name].file_size,
                    sha256=x,
                    archive_matches=x == y,
                    v52_matches=x == old[name],
                )
            )
    for p in sorted(parent.glob("*/*.pszx")):
        with (
            zipfile.ZipFile(p) as package,
            zipfile.ZipFile(io.BytesIO(package.read("Library.zip"))) as library,
        ):
            names = library.namelist()
            terms = [
                "ecco",
                "4400",
                "hercules",
                "ygemp00574",
                "glue",
                "dispenser",
                "sealer",
                "adhesive",
                "fo110",
            ]
            hits = {k: [n for n in names if k in n.lower()][:12] for k in terms}
            study = next(i for i in package.infolist() if i.filename.lower().endswith(".psz"))
            raw = package.read(study)
            markers = {
                k: 0
                for k in [
                    "ecco_",
                    "irb4400",
                    "irb_4400",
                    "irb 4400",
                    "hercules",
                    "ygemp00574",
                    "isvwobj_pegsus",
                    "kr360_r2830",
                ]
            }
            with zipfile.ZipFile(io.BytesIO(raw)) as nested:
                xml = [x for x in nested.infolist() if x.filename.lower().endswith(".xml")]
                for x in xml:
                    with nested.open(x) as stream:
                        tail = b""
                        for chunk in iter(lambda: stream.read(1 << 20), b""):
                            block = tail + chunk.lower()
                            for k in markers:
                                if k.encode() in block or k.encode("utf-16le") in block:
                                    markers[k] += 1
                            tail = block[-40:]
            scene.append(
                dict(
                    package=p.name,
                    library_members=len(names),
                    name_hits=hits,
                    study_markers=markers,
                    xml_files=len(xml),
                )
            )
    assert all(x["archive_matches"] and x["v52_matches"] for x in rows)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    a.output.write_text(
        json.dumps(dict(files=rows, neighbouring_studies=scene), ensure_ascii=False, indent=2), "utf-8"
    )
    print(len(rows), [(s["package"], s["xml_files"], s["study_markers"]) for s in scene])


if __name__ == "__main__":
    main()
