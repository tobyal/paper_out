"""Verify and extract the private V5 archive without native tar locale decoding."""
import hashlib
import json
import tarfile
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


def main():
    delivery = Path(__file__).resolve().parents[1] / 'deliveries'
    stem = 'industrial_cppflow_v5_20261209'
    archive = delivery / (stem + '.tgz')
    manifest_path = delivery / (stem + '.manifest.json')
    receipt = json.loads((delivery / (stem + '.verification.json')).read_text(encoding='utf-8-sig'))
    manifest = json.loads(manifest_path.read_text(encoding='utf-8-sig'))
    if receipt['status'] != 'VERIFIED' or manifest['git_commit'] != receipt['git_commit']:
        raise ValueError('Server receipt/manifest identity mismatch')
    if archive.stat().st_size != receipt['archive_bytes'] or digest(archive) != receipt['archive_sha256']:
        raise ValueError('Archive size or SHA256 differs from server')
    if digest(manifest_path) != receipt['manifest_sha256']:
        raise ValueError('Manifest SHA256 differs from server')
    snapshot = delivery / 'v5_snapshot_20261209'
    if snapshot.exists():
        raise FileExistsError('Snapshot already exists; preserve and inspect before retrying')
    entries = list(manifest['files']) + [dict(
        path='deliveries/' + manifest_path.name,
        bytes=manifest_path.stat().st_size, sha256=receipt['manifest_sha256'])]
    expected = {}
    case_names = set()
    for entry in entries:
        name = entry['path']
        parts = PurePosixPath(name)
        if (parts.is_absolute() or not parts.parts or '..' in parts.parts
                or str(parts) != name or '\\' in name or ':' in name):
            raise ValueError('Unsafe archive path: ' + name)
        if name.casefold() in case_names:
            raise ValueError('Duplicate or case-colliding entry: ' + name)
        case_names.add(name.casefold())
        expected[name] = entry
    if len(manifest['files']) != receipt['verified_files']:
        raise ValueError('Manifest file count differs from server')
    snapshot.mkdir()
    checked = set()
    total_bytes = 0
    with tarfile.open(archive, 'r|gz', encoding='utf-8', errors='strict') as bundle:
        for member in bundle:
            name = member.name
            if not member.isfile() or name not in expected or name in checked:
                raise ValueError('Unexpected archive member: ' + name)
            entry = expected[name]
            if member.size != entry['bytes']:
                raise ValueError('Size mismatch: ' + name)
            target = snapshot.joinpath(*PurePosixPath(name).parts)
            # Create regular files below a new root; never invoke tar.extract.
            target.parent.mkdir(parents=True, exist_ok=True)
            with bundle.extractfile(member) as source, target.open('xb') as destination:
                for block in iter(lambda: source.read(1024 * 1024), b''):
                    destination.write(block)
            if target.stat().st_size != entry['bytes'] or digest(target) != entry['sha256']:
                raise ValueError('Extracted file hash mismatch: ' + name)
            checked.add(name)
            total_bytes += member.size
            if len(checked) % 1000 == 0:
                print('Verified extracted files:', len(checked), flush=True)
    if checked != set(expected):
        raise ValueError('Missing archive members')
    result = dict(status='VERIFIED', snapshot_path=str(snapshot), archive=archive.name,
                  archive_sha256=receipt['archive_sha256'], archive_bytes=archive.stat().st_size,
                  manifest_sha256=receipt['manifest_sha256'], git_commit=manifest['git_commit'],
                  verified_files=len(manifest['files']), verified_bytes=total_bytes-manifest_path.stat().st_size,
                  verified_at=datetime.now(timezone.utc).isoformat(), verifier_sha256=digest(Path(__file__)),
                  method='Python tarfile UTF-8 headers; whitelist; regular files only; extracted file SHA256')
    (delivery / (stem + '.local_verification.json')).write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
