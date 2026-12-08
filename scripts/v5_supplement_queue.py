"""Run the prespecified K175/80 Flow rescue after primary pool reselection."""
import subprocess,os,time
from v5_common import *
while not (OUT/'reselection_completed.json').exists():time.sleep(5)
name='flow175_seed1';out=OUT/'supplements'/name;out.mkdir(parents=True,exist_ok=True);records=read(out/'execution.json') if (out/'execution.json').exists() else []
for stage in ['prepare','plan','audit','select','validate']:
    if stage!='prepare' and (out/(stage+'_completed.json')).exists():continue
    python='envs/geometry/bin/python' if stage in ['audit','validate'] else 'envs/planning/bin/python'
    command=[python,'scripts/v5_supplement.py','--name',name,'--stage',stage]
    record=dict(stage=stage,command=command,started_unix=time.time());records.append(record);write(out/'execution.json',records)
    with (out/(stage+'_queue.log')).open('a') as f:record['exit_code']=subprocess.run(command,cwd=ROOT,env=os.environ.copy(),stdout=f,stderr=subprocess.STDOUT).returncode
    record['finished_unix']=time.time();write(out/'execution.json',records)
    if record['exit_code']:raise RuntimeError('Supplement failed: '+stage)
print('SUPPLEMENT GEOMETRY COMPLETED',name,flush=True)
