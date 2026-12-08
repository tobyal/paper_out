"""Finite V5 rescue protocol: remaining K175/80 tasks, then numeric rescue only."""
import time,subprocess,os
from v5_common import *

log=OUT/'rescue_execution.json';records=read(log) if log.exists() else []
def run(name,tasks,method):
    out=OUT/'supplements'/name
    for stage in ['prepare','plan','bounded']:
        marker=out/('config.json' if stage=='prepare' else 'plan_completed.json' if stage=='plan' else 'validated.json')
        if marker.exists():
            if stage=='prepare':assert set(read(marker)['tasks'])==set(tasks) and read(marker)['method']==method
            continue
        command=['envs/planning/bin/python','-u','scripts/v5_supplement.py','--name',name,'--stage',stage]
        if stage=='prepare':command+=['--method',method,'--tasks',*sorted(tasks)]
        if stage=='bounded':command=['envs/planning/bin/python','-u','scripts/v5_supplement_global_audit.py','--name',name,'--workers','4']
        row=dict(name=name,stage=stage,tasks=sorted(tasks),command=command,started_unix=time.time());records.append(row);write(log,records)
        out.mkdir(parents=True,exist_ok=True)
        with (out/('coordinator_'+stage+'.log')).open('a') as stream:
            row['exit_code']=subprocess.run(command,cwd=ROOT,env=os.environ.copy(),stdout=stream,stderr=subprocess.STDOUT).returncode
        row['finished_unix']=time.time();write(log,records)
        assert row['exit_code']==0,row

while not (OUT/'reselection_completed.json').exists() or not (OUT/'audit_dense/completed.json').exists():time.sleep(5)
selected=read(OUT/'selected.json');validation=read(OUT/'validation_index.json')
failed={task for task,row in selected.items() if not row['surface_online_passed'] or validation.get(task,{}).get('status')!='DENSE_READY'}
batch_a=OUT/'supplements/flow175_seed1_a'
remaining=failed-set(read(batch_a/'config.json')['tasks'])
if remaining:run('flow175_seed1_b',remaining,'flow')
while not (batch_a/'select_completed.json').exists():time.sleep(5)
# Online failures cannot be recovered by subsequent validation. Start their
# numerical rescue while independently validating the four online Flow paths.
online_failed=set(failed)
for name in ['flow175_seed1_a','flow175_seed1_b']:
    out=OUT/'supplements'/name
    if (out/'selected.json').exists():online_failed-={task for task,row in read(out/'selected.json').items() if row['surface_online_passed']}
if online_failed:run('numeric175_seed1',online_failed,'numeric')
while not (batch_a/'validated.json').exists():time.sleep(5)
for name in ['flow175_seed1_a','flow175_seed1_b']:
    out=OUT/'supplements'/name
    if (out/'validation_index.json').exists():failed-={task for task,row in read(out/'validation_index.json').items() if row['status']=='DENSE_READY'}
extra=failed-online_failed
if extra:run('numeric175_geometry_extra',extra,'numeric')
write(OUT/'rescue_completed.json',dict(status='COMPLETED',flow_b_tasks=sorted(remaining),numeric_tasks=sorted(online_failed),numeric_geometry_extra=sorted(extra),coordinator_sha256=sha(__file__)))
