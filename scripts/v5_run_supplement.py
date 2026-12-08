"""Execute one immutable, explicitly selected supplemental cohort with stage resume."""
import argparse,os,subprocess,time
from v5_common import *
p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--method',choices=['flow','numeric'],default='flow');p.add_argument('--tasks',nargs='*');a=p.parse_args()
out=OUT/'supplements'/a.name;out.mkdir(parents=True,exist_ok=True);records=read(out/'execution.json') if (out/'execution.json').exists() else []
for stage in ['prepare','plan','audit','select','validate']:
    if (stage=='prepare' and (out/'config.json').exists()) or (stage!='prepare' and (out/(stage+'_completed.json')).exists()):continue
    python='envs/geometry/bin/python' if stage in ['audit','validate'] else 'envs/planning/bin/python'
    command=[python,'scripts/v5_supplement.py','--name',a.name,'--stage',stage]
    if stage=='validate' and (out/'parallel_validation.json').exists():
        command=['envs/planning/bin/python','-u','scripts/v5_supplement_validate_parallel.py','--name',a.name,'--workers',str(read(out/'parallel_validation.json')['workers'])]
    if stage=='prepare':
        command+=['--method',a.method]
        if a.tasks:command+=['--tasks',*a.tasks]
    record=dict(stage=stage,command=command,started_unix=time.time());records.append(record);write(out/'execution.json',records)
    with (out/(stage+'_queue.log')).open('a') as f:record['exit_code']=subprocess.run(command,cwd=ROOT,env=os.environ.copy(),stdout=f,stderr=subprocess.STDOUT).returncode
    record['finished_unix']=time.time();write(out/'execution.json',records)
    if record['exit_code']:raise RuntimeError('Supplement failed: '+stage)
print('SUPPLEMENT COMPLETED',a.name,flush=True)
