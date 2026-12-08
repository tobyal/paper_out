"""Create and verify a private V5 evidence overlay; never publish the archive."""
import argparse
import hashlib
import subprocess
import tarfile
from pathlib import Path

from industrial_cppflow.io import read_json, sha256, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', default='industrial_cppflow_v5_20261209')
    args = parser.parse_args()
    if Path(args.name).name != args.name:
        raise ValueError('Archive name must be a basename')
    root = Path(__file__).resolve().parents[1]
    delivery = root / 'deliveries'
    delivery.mkdir(exist_ok=True)
    archive = delivery / (args.name + '.tgz')
    manifest = delivery / (args.name + '.manifest.json')
    if archive.exists() or manifest.exists():
        raise FileExistsError('Prior delivery preserved; inspect before retrying')
    git = lambda *a: subprocess.check_output(['git', '-C', str(root), *a]).decode().strip()
    if git('diff', '--name-only') or git('diff', '--cached', '--name-only'):
        raise RuntimeError('Commit tracked source/report changes before packaging')
    result = read_json(root / 'results/aggregate/v5/summary.json')
    assert result['status'] == 'COMPLETED_WITH_MODEL_SCOPE_LIMITS'
    assert result['tasks']==162 and result['initial_audits']==162
    for name in ['source_verification', 'original_source_verification','reference_chain_verification','geometry_evidence_verification']:
        assert read_json(root / f'results/v5/{name}.json')['status'] == 'PASSED'
    assert read_json(root / 'results/v5/figures_verification.json')['status'] == 'PASSED'
    assert read_json(root / 'results/v5/videos_verification.json')['status'] == 'PASSED'
    assert read_json(root / 'results/v5/isaac_session_a/completed.json')['status'] == 'COMPLETED'
    tracked = subprocess.check_output(['git', '-C', str(root), 'ls-files', '-z']).decode().split('\0')
    files = {root / name for name in tracked if name and (root / name).is_file()}
    files.update(p for p in (root / 'results/v5').rglob('*')
                 if p.is_file() and not p.is_symlink() and '__pycache__' not in p.parts)
    # Include reused task evidence and every original target; large CAD/weights stay
    # in the existing authorized dependency installation.
    for row in read_json(root/'results/v5/manifest.json')['tasks']:
        files.add(root/row['target'])
        if row['reused']:
            files.update(p for p in (root/row['pool']).parent.rglob('*') if p.is_file() and '__pycache__' not in p.parts)
    for stage in ['initial','final','dense']:
        for row in read_json(root/f'results/v5/audit_{stage}/index.json').values():
            files.update(p for p in (root/row['directory']).rglob('*') if p.is_file())
            identity=read_json(root/row['directory']/'summary.json')['identity']
            files.add(root/identity['path'])
    for row in read_json(root/'results/v5/final_selection.json')['selection']:
        files.update(p for p in (root/row['path']).parent.rglob('*') if p.is_file() and '__pycache__' not in p.parts)
    entries = []
    for path in sorted(files):
        if path.is_symlink() or not path.resolve().is_relative_to(root):
            raise ValueError(f'Unexpected symlink or outside file: {path}')
        entries.append(dict(path=path.relative_to(root).as_posix(),
                            bytes=path.stat().st_size, sha256=sha256(path)))
    write_json(manifest, dict(
        git_commit=git('rev-parse', 'HEAD'), base_git_commit=git('rev-parse', '5e5215e'),
        scope='Private V5 evidence overlay; do not publish CAD, paths, screenshots or archive',
        requires=['Existing original assets and V2 weights', 'Pinned upstream and runtime installations',
                  'V4.2 historical containment proofs', 'Previous collision-audit topology cache'],
        files=entries))
    with tarfile.open(archive, 'w:gz', compresslevel=1, dereference=False) as bundle:
        for entry in entries:
            bundle.add(root / entry['path'], arcname=entry['path'], recursive=False)
        bundle.add(manifest, arcname='deliveries/' + manifest.name, recursive=False)
    expected = {r['path']: (r['bytes'], r['sha256']) for r in entries}
    expected['deliveries/' + manifest.name] = (manifest.stat().st_size, sha256(manifest))
    checked = set()
    with tarfile.open(archive, 'r|gz') as bundle:
        for member in bundle:
            if not member.isfile() or member.name not in expected or member.name in checked:
                raise ValueError(f'Unexpected archive member: {member.name}')
            size, digest = expected[member.name]
            assert member.size == size, member.name
            actual = hashlib.sha256()
            with bundle.extractfile(member) as source:
                for block in iter(lambda: source.read(1024 * 1024), b''):
                    actual.update(block)
            assert actual.hexdigest() == digest, member.name
            checked.add(member.name)
    assert checked == set(expected)
    receipt = dict(status='VERIFIED', archive=archive.name, git_commit=git('rev-parse', 'HEAD'),
                   archive_sha256=sha256(archive), archive_bytes=archive.stat().st_size,
                   manifest_sha256=sha256(manifest), verified_files=len(entries))
    write_json(delivery / (args.name + '.verification.json'), receipt)
    print(receipt, flush=True)


if __name__ == '__main__':
    main()
