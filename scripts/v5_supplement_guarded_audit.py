"""Bounded, task-disjoint supplementary audits; unresolved is never accepted."""
import argparse,time,subprocess,os
from v5_common import *
from v5_supplement import row_for

p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--shard',type=int);p.add_argument('--workers',type=int,default=4);a=p.parse_args()
out=OUT/'supplements'/a.name;cfg=read(out/'config.json')
assert cfg['source_sha256']==sha(ROOT/'scripts/v5_supplement.py')
if a.shard is not None:
    from v5_audit_guarded import AuditScene,audit
    scene=None
    for task in cfg['tasks'][a.shard::a.workers]:
        row=row_for(task,out);folder=out/'audit_initial'/task
        if (folder/'summary.json').exists():
            s=read(folder/'summary.json');assert s['identity']['sha256']==row['initial_sha256'] and sha(folder/'queries.npz')==s['query_sha256'];continue
        if scene is None:scene=AuditScene()
        audit(scene,load(ROOT/row['initial_path']),folder,dict(key=task,path=row['initial_path'],sha256=row['initial_sha256'],
            audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),guard_code_sha256=sha(ROOT/'scripts/v5_audit_guarded.py'),wrapper_sha256=sha(__file__)))
else:
    started=time.time();children=[]
    for shard in range(a.workers):
        log=(out/('audit_bounded_'+str(shard)+'.log')).open('a')
        child=subprocess.Popen(['envs/geometry/bin/python','-u',__file__,'--name',a.name,'--shard',str(shard),'--workers',str(a.workers)],stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy());children.append((child,log))
    for child,log in children:
        code=child.wait();log.close();assert code==0,code
    index={}
    for task in cfg['tasks']:
        folder=out/'audit_initial'/task;s=read(folder/'summary.json');assert sha(folder/'queries.npz')==s['query_sha256']
        index[task]=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'))
    write(out/'audit_initial/index.json',index)
    write(out/'audit_completed.json',dict(status='COMPLETED',started_unix=started,finished_unix=time.time(),source_sha256=sha(__file__),bounded=True))
    subprocess.run(['envs/planning/bin/python','scripts/v5_run_supplement.py','--name',a.name],check=True,env=os.environ.copy())
