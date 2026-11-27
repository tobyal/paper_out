"""Record reproducibility metadata without exposing credentials or other users' processes."""
import subprocess,sys,os,platform
from pathlib import Path
from industrial_cppflow.io import write_json,sha256

out=Path('results/environment');out.mkdir(parents=True,exist_ok=True)
repos={}
for name in ('cppflow','ikflow','jrl','cppflow_paper','ikflow_paper','jrl_paper'):
    directory=Path('external')/name
    repos[name]={'commit':subprocess.check_output(['git','-C',str(directory),'rev-parse','HEAD'],text=True).strip(),
                 'status':subprocess.check_output(['git','-C',str(directory),'status','--short'],text=True).strip()}
files={str(p):sha256(p) for folder in ('src','scripts','tests','configs') for p in Path(folder).rglob('*') if p.is_file() and '__pycache__' not in str(p)}
weights={str(p):sha256(p) for p in (Path.home()/'.cache/ikflow/models').glob('*.pkl')}
write_json(out/'provenance.json',{'python':sys.version,'platform':platform.platform(),'repos':repos,'source_hashes':files,
    'official_weights_sha256':weights,'local_debug_weights':{str(p):sha256(p) for p in Path('checkpoints').glob('*/best_weights.pkl')},
    'gpu':subprocess.check_output(['nvidia-smi','--query-gpu=index,name,driver_version,memory.total','--format=csv,noheader'],text=True)})
for name in ('planning','paper','geometry'):
    result=subprocess.run(['envs/bootstrap/bin/uv','pip','freeze','--python',f'envs/{name}/bin/python'],capture_output=True,text=True)
    (out/(name+'_freeze.txt')).write_text(result.stdout+result.stderr)
print('Recorded commits, clean/dirty state, source/weight hashes, environments and hardware')
