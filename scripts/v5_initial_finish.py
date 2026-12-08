"""Finish a fixed pending initial-audit cohort with task-disjoint workers."""
import argparse,os,subprocess
from v5_common import *
from v5_audit_global import AuditScene,audit
p=argparse.ArgumentParser();p.add_argument('--shard',type=int);p.add_argument('--workers',type=int,default=4);a=p.parse_args()
todo=OUT/'initial_audit_finish_tasks.json'
if a.shard is not None:
    scene=None
    for task in read(todo)['tasks'][a.shard::a.workers]:
        row=initial(next(r for r in population() if r['task']==task));folder=OUT/'audit_initial'/task
        if (folder/'summary.json').exists():continue
        if scene is None:scene=AuditScene()
        audit(scene,load(ROOT/row['initial_path']),folder,dict(key=task,path=row['initial_path'],sha256=row['initial_sha256'],old_success=row['initial_success'],
            audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),guard_code_sha256=sha(ROOT/'scripts/v5_audit_global.py'),wrapper_sha256=sha(__file__)))
else:
    if not todo.exists():write(todo,dict(tasks=[r['task'] for r in population() if not r['reused'] and not(OUT/'audit_initial'/r['task']/'summary.json').exists()]))
    children=[]
    for shard in range(a.workers):
        log=(OUT/'logs'/('initial_finish_'+str(shard)+'.log')).open('a')
        children.append((subprocess.Popen(['envs/geometry/bin/python','-u',__file__,'--shard',str(shard),'--workers',str(a.workers)],stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy()),log))
    for child,log in children:
        code=child.wait();log.close();assert code==0
    write(OUT/'initial_finish_completed.json',dict(status='COMPLETED',tasks=read(todo)['tasks'],source_sha256=sha(__file__)))
