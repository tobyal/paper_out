"""Create and verify a private V3 overlay archive after frozen jobs finish."""
import argparse,hashlib,json,subprocess,tarfile
from pathlib import Path
from industrial_cppflow.io import read_json,write_json,sha256


def main():
    p=argparse.ArgumentParser();p.add_argument('--name',default='industrial_cppflow_v3_20261128');a=p.parse_args()
    if Path(a.name).name!=a.name:raise ValueError('name must be a basename')
    root=Path('.').resolve();delivery=root/'deliveries';delivery.mkdir(exist_ok=True)
    archive=delivery/(a.name+'.tgz');manifest=delivery/(a.name+'.manifest.json')
    if archive.exists() or manifest.exists():raise FileExistsError('Prior delivery preserved; choose a new name')
    required=['fast_all162_cpp_seed1','fast_all162_numeric_seed1','fast_r12_ablation_corrected_seed2','fast_r12_mesh_seed1']
    required += ['fast_r12_model_'+name for name in ['v2_20k','fk_weak_bounds','fk_strong_bounds','nll_reset10k','nll_extended100k']]
    required += ['fast_r12_damping'+level+'_seed2' for level in ['1e4','1e3','1e2']]
    for name in required:
        ledger=read_json(root/'results/v3'/name/'ledger.json')
        if ledger['completed_runs']!=ledger['planned_runs']:raise RuntimeError('Incomplete cohort: '+name)
    independent=read_json(root/'results/v3/mesh_seed1_fcl_full/validation.json')
    if independent['status']!='COMPLETED' or len(independent['results'])!=48:raise RuntimeError('Incomplete independent geometry audit')
    models=sorted((root/'checkpoints').glob('abb_v3_*'))
    for model in models:
        if read_json(model/'status.json')['status'] not in ('PASSED','COMPLETED'):raise RuntimeError('Training still running: '+str(model))
        if read_json(model/'weights_manifest.json')['weights_sha256']!=sha256(model/'best_weights.pkl'):raise ValueError('Model identity mismatch')
    tracked=subprocess.check_output(['git','ls-files','-z']).decode().split('\0')
    files={root/name for name in tracked if name and (root/name).is_file()}
    for folder in [root/'results/v3',*models]:
        files.update(path for path in folder.rglob('*') if path.is_file() and not path.is_symlink() and '__pycache__' not in path.parts)
    files=sorted(files);entries=[]
    for path in files:
        if not path.resolve().is_relative_to(root):raise ValueError('File outside project')
        entries.append(dict(path=path.relative_to(root).as_posix(),bytes=path.stat().st_size,sha256=sha256(path)))
    write_json(manifest,dict(git_commit=subprocess.check_output(['git','rev-parse','HEAD']).decode().strip(),
        format='Private V3 overlay for existing project; contains checkpoints and private trajectories, not for GitHub.',
        requires='Existing V2 original data, assets, upstream revisions and runtimes; V3 does not duplicate raw vehicle meshes or environments.',
        base_v2_archive_sha256='353e467ace6d6e899f9999169767a8e28ec55929435b07b7e582be120353b0d8',
        files=entries))
    with tarfile.open(archive,'w:gz',compresslevel=1,dereference=True) as tar:
        for entry in entries:tar.add(root/entry['path'],arcname=entry['path'],recursive=False)
        tar.add(manifest,arcname='deliveries/'+manifest.name,recursive=False)
    expected={r['path']:r['sha256'] for r in entries};checked=0
    with tarfile.open(archive,'r|gz') as tar:
        for item in tar:
            if item.name not in expected:continue
            source=tar.extractfile(item);digest=hashlib.sha256()
            for block in iter(lambda:source.read(1024*1024),b''):digest.update(block)
            if digest.hexdigest()!=expected[item.name]:raise AssertionError('Archive mismatch: '+item.name)
            checked+=1
    assert checked==len(entries)
    result=dict(archive=archive.name,archive_sha256=sha256(archive),archive_bytes=archive.stat().st_size,
        manifest_sha256=sha256(manifest),verified_files=checked,status='VERIFIED')
    write_json(delivery/(a.name+'.verification.json'),result);print(json.dumps(result),flush=True)


if __name__=='__main__':main()
