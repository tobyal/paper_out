"""Audit all initial paths, reusing the 33 already verified V4.2 audits."""
from v5_common import *
from v42_audit import AuditScene,audit
out=OUT/'audit_initial';out.mkdir(parents=True,exist_ok=True);index={};results=[];scene=None
for row in population():
    if not row['reused']:continue
    folder=ROOT/'results/v42/audit_flow'/('flow_'+row['task']);s=read(folder/'summary.json')
    assert s['identity']['sha256']==row['initial_sha256'] and sha(folder/'queries.npz')==s['query_sha256']
    index[row['task']]=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'),reused=True)
write(out/'index.json',index)
for row in population():
    if row['reused']:continue
    r=wait_initial(row);folder=out/r['task'];identity=dict(key=r['task'],path=r['initial_path'],sha256=r['initial_sha256'],
        old_success=r['initial_success'],audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__))
    if (folder/'summary.json').exists():
        s=read(folder/'summary.json');assert s['identity']==identity and sha(folder/'queries.npz')==s['query_sha256']
    else:
        if scene is None:scene=AuditScene()
        s=audit(scene,load(ROOT/r['initial_path']),folder,identity)
    results.append(s);index[r['task']]=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'),reused=False)
    write(out/'index.json',index);write(out/'partial.json',results)
assert len(index)==162 and len(results)==129
write(out/'audit.json',dict(status='COMPLETED',paths=results,reused_paths=33,index=index))
print('ALL INITIAL AUDITS COMPLETE',len(index),flush=True)
