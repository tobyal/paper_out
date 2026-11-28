"""Private V4 overlay: current tracked code/reports and actual supplementary runs."""
import argparse,hashlib,subprocess,tarfile
from pathlib import Path
from industrial_cppflow.io import read_json,write_json,sha256

p=argparse.ArgumentParser();p.add_argument('--name',default='industrial_cppflow_v4_1_20261129');a=p.parse_args()
if Path(a.name).name!=a.name:raise ValueError('Archive name must be a basename')
root=Path('.').resolve();delivery=root/'deliveries';delivery.mkdir(exist_ok=True)
archive=delivery/(a.name+'.tgz');manifest=delivery/(a.name+'.manifest.json')
if archive.exists() or manifest.exists():raise FileExistsError('Prior delivery preserved')
verified=read_json('results/aggregate/v4/verification.json');assert verified['status']=='PASSED'
assert verified['new_collision_outputs']==51 and verified['new_simulated_paths']==2
tracked=subprocess.check_output(['git','ls-files','-z']).decode().split('\0')
files={root/name for name in tracked if name and (root/name).is_file()}
files.update(path for path in (root/'results/v4').rglob('*') if path.is_file() and not path.is_symlink() and '__pycache__' not in path.parts)
entries=[]
for path in sorted(files):
    if not path.resolve().is_relative_to(root):raise ValueError('Outside project')
    entries.append(dict(path=path.relative_to(root).as_posix(),bytes=path.stat().st_size,sha256=sha256(path)))
write_json(manifest,dict(git_commit=subprocess.check_output(['git','rev-parse','HEAD']).decode().strip(),
    scope='Private supplementary experiment overlay; do not publish archive or industrial screenshots',
    requires='Existing original assets, V2 weights, upstream/runtime installations and V3 evidence',
    base_v3_archive_sha256='e932e7ea3caa242a2af3054bc30eb5537f72119ce7d8a445d26ead0cf011b770',files=entries))
with tarfile.open(archive,'w:gz',compresslevel=1,dereference=True) as tar:
    for row in entries:tar.add(root/row['path'],arcname=row['path'],recursive=False)
    tar.add(manifest,arcname='deliveries/'+manifest.name,recursive=False)
expected={r['path']:r['sha256'] for r in entries};checked=0
with tarfile.open(archive,'r|gz') as tar:
    for member in tar:
        if member.name not in expected:continue
        source=tar.extractfile(member);digest=hashlib.sha256()
        for block in iter(lambda:source.read(1024*1024),b''):digest.update(block)
        assert digest.hexdigest()==expected[member.name],member.name
        checked+=1
assert checked==len(entries)
receipt=dict(status='VERIFIED',archive=archive.name,archive_sha256=sha256(archive),archive_bytes=archive.stat().st_size,
             manifest_sha256=sha256(manifest),verified_files=checked)
write_json(delivery/(a.name+'.verification.json'),receipt);print(receipt,flush=True)
