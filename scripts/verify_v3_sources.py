"""Verify untouched industrial inputs, pinned upstream trees, and trained weights."""
from pathlib import Path
import subprocess,argparse
from industrial_cppflow.io import read_json,write_json,sha256

p=argparse.ArgumentParser();p.add_argument('--output',default='results/aggregate/v3/source_verification.json');args=p.parse_args()
manifest=read_json('data/input_manifest.json');root=Path(manifest['source_root']);checked=[]
for row in manifest['files']:
    path=root/row['path'];actual=sha256(path)
    assert actual==row['sha256'] and path.stat().st_size==row['bytes'],row['path']
    checked.append(actual)
upstream={}
for name in ['cppflow','ikflow','jrl']:
    base='external/'+name
    status=subprocess.check_output(['git','-C',base,'status','--porcelain']).decode()
    assert not status,(name,status)
    upstream[name]=subprocess.check_output(['git','-C',base,'rev-parse','HEAD']).decode().strip()
models={}
for folder in sorted(Path('checkpoints').glob('abb_v3_*')):
    weights=read_json(folder/'weights_manifest.json');actual=sha256(folder/'best_weights.pkl')
    assert actual==weights['weights_sha256']
    info=read_json(folder/'manifest.json');implementation=sha256(folder/'implementation.py')
    if 'source_sha256' in info:assert implementation==info['source_sha256']
    models[folder.name]=dict(weights_sha256=actual,implementation_sha256=implementation,
        status=read_json(folder/'status.json')['status'])
write_json(args.output,dict(status='PASSED',
    unchanged_original_files=len(checked),original_input_manifest_sha256=sha256('data/input_manifest.json'),
    upstream_clean_revisions=upstream,models=models))
print('VERIFIED_ORIGINAL_FILES',len(checked),'UPSTREAM_TREES',len(upstream),'TRAINED_MODELS',len(models))
