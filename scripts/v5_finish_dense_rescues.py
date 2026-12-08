"""One targeted dense-reference correction per remaining TCP-failed task."""
import time,subprocess,os
from v5_common import *

def run(command,log):
    with log.open('a') as f:result=subprocess.run(command,env=os.environ.copy(),cwd=ROOT,stdout=f,stderr=subprocess.STDOUT)
    assert result.returncode==0,command

def process(root):
    vi=read(root/'validation_index.json')
    eligible=[t for t,v in vi.items() if v['status']=='DENSE_READY']
    while any(not(root/'validation'/t/'isaac/validation.json').exists() for t in eligible):time.sleep(5)
    run(['envs/planning/bin/python','scripts/analyze_v5.py'],OUT/'logs/analyze_dense_rescue.log')
    passed={r['task'] for r in read(OUT/'final_selection.json')['selection']}
    tasks=[t for t in eligible if t not in passed and (vi[t]['dense_pose_status']!='PASSED' or read(root/'validation'/t/'isaac/validation.json')['status']!='PASSED')]
    name='dense_finish_'+('primary' if root==OUT else root.name);out=OUT/'supplements'/name
    if (out/'config.json').exists():tasks=read(out/'config.json')['tasks']
    if not tasks:return
    if (out/'validated.json').exists():
        accepted=[t for t,v in read(out/'validation_index.json').items() if v['status']=='DENSE_READY']
        if all((out/'validation'/t/'isaac/validation.json').exists() for t in accepted):return
    out.mkdir(parents=True,exist_ok=True)
    run(['envs/planning/bin/python','-u','scripts/v5_dense_refine_inherited.py','--name',name,'--source-root',str(root.relative_to(ROOT)),'--tasks',*tasks],out/'refine_queue.log')
    run(['envs/geometry/bin/python','-u','scripts/v5_supplement.py','--name',name,'--stage','validate'],out/'validate_queue.log')
    accepted=[t for t,v in read(out/'validation_index.json').items() if v['status']=='DENSE_READY']
    while any(not(out/'validation'/t/'isaac/validation.json').exists() for t in accepted):time.sleep(5)

processed=set()
while True:
    roots=[OUT]+[p.parent for p in sorted((OUT/'supplements').glob('*/config.json')) if read(p).get('method') in ['flow','numeric']]
    for root in roots:
        marker=OUT/'audit_dense/completed.json' if root==OUT else root/'validated.json'
        if str(root) in processed or not marker.exists():continue
        process(root);processed.add(str(root))
        write(OUT/'dense_rescue_progress.json',dict(processed_roots=sorted(processed)))
    if (OUT/'rescue_completed.json').exists():
        latest=[OUT]+[p.parent for p in (OUT/'supplements').glob('*/config.json') if read(p).get('method') in ['flow','numeric']]
        if all(str(root) in processed for root in latest):break
    time.sleep(5)
write(OUT/'dense_rescues_completed.json',dict(status='COMPLETED',source_sha256=sha(__file__)))
