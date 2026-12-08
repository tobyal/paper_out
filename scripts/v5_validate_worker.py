"""Task-disjoint validation workers; retain exact V4.2 FCL and interpolation."""
import argparse,subprocess,time
import numpy as np
from v5_common import *
from v42_audit import AuditScene,audit
p=argparse.ArgumentParser();p.add_argument('--shard',type=int,required=True);p.add_argument('--workers',type=int,default=6);a=p.parse_args()
assigned={r['task'] for i,r in enumerate(population()) if i%a.workers==a.shard};scene=None;done=set()
def audit_or_reuse(folder,data,identity):
    global scene
    if (folder/'summary.json').exists():
        s=read(folder/'summary.json');assert s['identity']['sha256']==identity['sha256'] and sha(folder/'queries.npz')==s['query_sha256'];return s
    if scene is None:scene=AuditScene()
    return audit(scene,data,folder,identity)
while True:
    selected=read(OUT/'selected.json') if (OUT/'selected.json').exists() else {}
    for task,row in selected.items():
        if task not in assigned or task in done:continue
        record_path=OUT/'validation_records'/(task+'.json')
        if record_path.exists() and 'validation' in read(record_path):
            assert read(record_path)['source_sha256']==row['sha256'];done.add(task);continue
        record=dict(source_sha256=row['sha256'])
        if not row['surface_online_passed']:
            record['validation']=dict(status='INITIAL_RESELECTION_FAILED');write(record_path,record);done.add(task);continue
        path=ROOT/row['path'];assert sha(path)==row['sha256'];data=load(path)
        if row['existing_audit']:
            folder=ROOT/row['existing_audit'];s=read(folder/'summary.json');assert s['identity']['sha256']==row['sha256']
        else:
            folder=OUT/'audit_final'/task;identity=dict(key=task,path=row['path'],sha256=row['sha256'],audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__))
            s=audit_or_reuse(folder,data,identity)
        record['final']=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'),passed=clear(s));write(record_path,record)
        if not clear(s):
            record['validation']=dict(status='FINAL_FCL_FAILED');write(record_path,record);done.add(task);continue
        dense=OUT/'validation'/task/'dense'
        if not (dense/'dense_validation.json').exists():
            subprocess.run(['envs/planning/bin/python','scripts/prepare_dense_replay.py','--urdf','assets/assumption_robot/robot.urdf','--path',str(path),'--output-root',str(dense)],check=True)
        d=read(dense/'dense_validation.json');assert d['source_sha256']==row['sha256'];reference=dense/'reference.npz';ref=load(reference)
        assert np.array_equal(ref['T_C_B0'],data['T_C_B0']) and np.array_equal(ref['T_F_TCP'],data['T_F_TCP'])
        if np.array_equal(ref['q'],data['q']):ds=s;dfolder=folder;reused=True
        else:
            # Four V4.2 dense trajectories may be reused after explicit array identity.
            previous=ROOT/'results/v42/validation'/('flow_'+task)/'dense/reference.npz';old_audit=ROOT/'results/v42/audit_repairs'/('flow_'+task+'_dense')
            old_data=load(previous) if previous.exists() else None
            if old_data is not None and (old_audit/'summary.json').exists() and all(np.array_equal(ref[k],old_data[k]) for k in ['q','T_C_B0','T_F_TCP','nominal_tcp_target']):
                dfolder=old_audit;ds=read(dfolder/'summary.json');assert ds['identity']['sha256']==sha(previous);reused=True
            else:
                dfolder=OUT/'audit_dense'/task;identity=dict(key=task+'_dense',path=str(reference.relative_to(ROOT)),sha256=sha(reference),audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__))
                ds=audit_or_reuse(dfolder,ref,identity);reused=False
        record['dense']=dict(directory=str(dfolder.relative_to(ROOT)),summary_sha256=sha(dfolder/'summary.json'),reference_sha256=sha(reference),passed=clear(ds),identical_q_reused=reused)
        record['validation']=dict(status='DENSE_READY' if clear(ds) else 'DENSE_FCL_FAILED',dense_pose_status=d['pose_status'],dense_reference=str(reference.relative_to(ROOT)),
            reference_sha256=sha(reference),dense_states=len(ref['q']),position_max_mm=d['position_max_mm'],rotation_max_deg=d['rotation_max_deg'])
        write(record_path,record);done.add(task);print('VALIDATED',task,record['validation'],flush=True)
    write(OUT/'workers/validation'/f'{a.shard}.json',dict(completed=sorted(done),finished=done==assigned))
    if done==assigned:break
    time.sleep(3)
