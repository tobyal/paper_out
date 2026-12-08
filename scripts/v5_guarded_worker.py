"""Resume one initial-audit shard with the conservative numerical guard."""
import argparse
from v5_common import *
from v5_audit_guarded import AuditScene,audit
p=argparse.ArgumentParser();p.add_argument('--shard',type=int,required=True);p.add_argument('--workers',type=int,default=4);a=p.parse_args()
scene=None;completed=[]
for i,row in enumerate(r for r in population() if not r['reused']):
    if i%a.workers!=a.shard:continue
    r=initial(row);folder=OUT/'audit_initial'/r['task']
    if (folder/'summary.json').exists():
        s=read(folder/'summary.json');assert s['identity']['sha256']==r['initial_sha256'] and sha(folder/'queries.npz')==s['query_sha256']
    else:
        if scene is None:scene=AuditScene()
        identity=dict(key=r['task'],path=r['initial_path'],sha256=r['initial_sha256'],old_success=r['initial_success'],
            audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),guard_code_sha256=sha(ROOT/'scripts/v5_audit_guarded.py'),wrapper_sha256=sha(__file__))
        s=audit(scene,load(ROOT/r['initial_path']),folder,identity)
    completed.append(r['task']);write(OUT/'workers/initial'/f'{a.shard}.json',dict(completed=completed,finished=False))
write(OUT/'workers/initial'/f'{a.shard}.json',dict(completed=completed,finished=True))
