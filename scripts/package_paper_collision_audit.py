"""Prepare a combined PDF and package public/private collision-audit deliveries.

Packages do not include source CAD, trained weights, or saved q files. Existing
private project inputs are required to rerun the geometric checks.
"""
import argparse
import json
import shutil
import subprocess
import zipfile
from pathlib import Path
from paper_collision_common import ROOT, PUBLIC, PRIVATE, sha, write


def prepare():
    original = ROOT/'results/paper_final_v2_private/reused_nodes'
    target = PRIVATE/'views_original'; target.mkdir(exist_ok=True)
    manifest = json.loads((original/'render_manifest.json').read_text())
    for frame in manifest['frames']:
        shutil.copy2(original/frame['image'], target/frame['image'])
    shutil.copy2(original/'render_manifest.json', target/'render_manifest.json')
    logs = PRIVATE/'logs'; logs.mkdir(exist_ok=True)
    for p in (ROOT/'results').glob('paper_collision_*.log'): shutil.copy2(p, logs/p.name)
    pdfs = [PRIVATE/'multiview'/name for name in [
        'C1_E4_mesh_off_on_multiview.pdf', 'C2_M1_E5_R11_multiview.pdf', 'C3_E5_R22_multiview.pdf']]
    pdfs += [PUBLIC/'C4_saved_node_surface_clearance.pdf']
    pdfs += [PRIVATE/'revised_figures'/name for name in [
        'M1_station_single_robot_path.pdf', 'E4_02_mesh_configuration_cases.pdf', 'E5_01_isaac_motion.pdf']]
    output = PRIVATE/'COLLISION_AUDIT_FIGURES.pdf'
    subprocess.run(['pdfunite', *map(str, pdfs), str(output)], check=True)
    info = subprocess.check_output(['pdfinfo', str(output)], text=True)
    assert 'Pages:           7' in info
    write(PRIVATE/'combined_pdf_manifest.json', dict(pages=[dict(page=i+1, file=str(p.relative_to(ROOT)), sha256=sha(p)) for i,p in enumerate(pdfs)],
        output_sha256=sha(output), note='Exact source PDF pages concatenated; individually rendered and visually inspected.'))
    print('Prepared original views, logs, and 7-page figure PDF')


def package():
    commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    files = list(PUBLIC.rglob('*'))
    files += list((ROOT/'scripts').glob('paper_collision_*.py'))
    files += [ROOT/'scripts'/name for name in ['verify_paper_collision_delivery.py', 'package_paper_collision_audit.py',
        'final_paper_diagrams.py', 'final_paper_experiments.py', 'paper_final_v2.py', 'paper_final_v2_data.py']]
    files += list((ROOT/'src').rglob('*.py'))
    files += [ROOT/'pyproject.toml']
    public_files = sorted({p for p in files if p.is_file() and not p.name.startswith('review_')})
    private_files = sorted(set(public_files + [p for p in PRIVATE.rglob('*') if p.is_file()
        and p.name != 'DELIVERY.json' and not p.name.startswith('review_')]))
    dest = ROOT/'deliveries'; dest.mkdir(exist_ok=True)
    receipts = []
    for label, payload in [('public', public_files), ('private', private_files)]:
        out = dest/f'industrial_cppflow_collision_audit_20261204_{label}.zip'
        if out.exists(): raise FileExistsError(out)
        manifest = dict(source_commit=commit, privacy=label,
            inputs='Existing project CAD, saved q and upstream dependencies are required; excluded from this archive.',
            files={str(p.relative_to(ROOT)).replace('\\', '/'): sha(p) for p in payload})
        with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
            for p in payload: z.write(p, p.relative_to(ROOT).as_posix())
            z.writestr('PACKAGE_MANIFEST.json', json.dumps(manifest, indent=2, ensure_ascii=False))
        with zipfile.ZipFile(out) as z:
            assert z.testzip() is None
            import hashlib
            for name, digest in manifest['files'].items(): assert hashlib.sha256(z.read(name)).hexdigest() == digest
        receipts.append(dict(file=str(out.relative_to(ROOT)), sha256=sha(out), bytes=out.stat().st_size,
                             files=len(payload), source_commit=commit))
        print(json.dumps(receipts[-1]), flush=True)
    write(PRIVATE/'DELIVERY.json', dict(status='PASSED', archives=receipts,
        all_archive_member_hashes_verified=True, source_assets_included=False))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__); p.add_argument('action', choices=['prepare', 'package']); a = p.parse_args()
    prepare() if a.action == 'prepare' else package()
