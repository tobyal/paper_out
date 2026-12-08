"""Run exactly the 129 new windows with the unchanged frozen V4 planner."""
import os,sys,json,subprocess,time
from pathlib import Path
from industrial_cppflow.io import write_json
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'results/v5'
manifest=json.loads((OUT/'manifest.json').read_text());tasks=[r['task'] for r in manifest['tasks'] if not r['reused']]
assert len(tasks)==129
code=OUT/'code_initial'
command=[sys.executable,str(code/'scripts/v4_collision_plan.py'),'--checkpoint-root','checkpoints/abb_v2_capacity12_100k_seed0',
    '--output-root','results/v5/initial','--robot','ALL','--tasks',*tasks,'--candidate-source','flow','--variants','mesh_on',
    '--k','64','--refine-steps','40','--seed','1','--budget','50','--resume']
record=dict(command=command,started_unix=time.time(),status='RUNNING',gpu=os.environ.get('CUDA_VISIBLE_DEVICES'))
write_json(OUT/'initial_execution.json',record)
with (OUT/'logs/initial.log').open('a') as f:
    record['exit_code']=subprocess.run(command,cwd=ROOT,env=dict(os.environ,PYTHONPATH=str(code/'src')),stdout=f,stderr=subprocess.STDOUT).returncode
record.update(finished_unix=time.time(),status='COMPLETED' if record['exit_code']==0 else 'FAILED')
write_json(OUT/'initial_execution.json',record)
sys.exit(record['exit_code'])
