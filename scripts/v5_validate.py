"""Independently audit selected paths and the exact dense commands used in Isaac."""
import subprocess,time
import numpy as np
from v5_common import *
from v42_audit import AuditScene,audit

def main():
    folders={x:OUT/('audit_'+x) for x in ['final','dense']}
    for p in folders.values():p.mkdir(parents=True,exist_ok=True)
    indexes={x:read(p/'index.json') if (p/'index.json').exists() else {} for x,p in folders.items()}
    processed=read(OUT/'validation_index.json') if (OUT/'validation_index.json').exists() else {};scene=None
    while True:
        selected=read(OUT/'selected.json') if (OUT/'selected.json').exists() else {}
        for task,row in selected.items():
            if task in processed:continue
            if not row['surface_online_passed']:
                processed[task]=dict(status='INITIAL_RESELECTION_FAILED');write(OUT/'validation_index.json',processed);continue
            path=ROOT/row['path'];assert sha(path)==row['sha256'];data=load(path)
            if row['existing_audit']:
                folder=ROOT/row['existing_audit'];s=read(folder/'summary.json');assert s['identity']['sha256']==row['sha256']
            else:
                folder=folders['final']/task
                identity=dict(key=task,path=row['path'],sha256=row['sha256'],audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__))
                if scene is None:scene=AuditScene()
                s=audit(scene,data,folder,identity)
            indexes['final'][task]=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'),passed=clear(s))
            write(folders['final']/'index.json',indexes['final'])
            if not clear(s):
                processed[task]=dict(status='FINAL_FCL_FAILED');write(OUT/'validation_index.json',processed);continue
            dense=OUT/'validation'/task/'dense'
            if not (dense/'dense_validation.json').exists():
                subprocess.run(['envs/planning/bin/python','scripts/prepare_dense_replay.py','--urdf','assets/assumption_robot/robot.urdf','--path',str(path),'--output-root',str(dense)],check=True)
            d=read(dense/'dense_validation.json');assert d['source_sha256']==row['sha256'];reference=dense/'reference.npz';ref=load(reference)
            assert np.array_equal(ref['T_C_B0'],data['T_C_B0']) and np.array_equal(ref['T_F_TCP'],data['T_F_TCP'])
            if np.array_equal(ref['q'],data['q']):
                ds=s;dfolder=folder;reused=True
            else:
                dfolder=folders['dense']/task;identity=dict(key=task+'_dense',path=str(reference.relative_to(ROOT)),sha256=sha(reference),audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__))
                if scene is None:scene=AuditScene()
                ds=audit(scene,ref,dfolder,identity);reused=False
            indexes['dense'][task]=dict(directory=str(dfolder.relative_to(ROOT)),summary_sha256=sha(dfolder/'summary.json'),reference_sha256=sha(reference),
                passed=clear(ds),identical_q_reused=reused)
            write(folders['dense']/'index.json',indexes['dense'])
            processed[task]=dict(status='DENSE_READY' if clear(ds) else 'DENSE_FCL_FAILED',dense_pose_status=d['pose_status'],dense_reference=str(reference.relative_to(ROOT)),
                reference_sha256=sha(reference),dense_states=len(ref['q']),position_max_mm=d['position_max_mm'],rotation_max_deg=d['rotation_max_deg'])
            write(OUT/'validation_index.json',processed);print('VALIDATED',task,processed[task],flush=True)
        if (OUT/'reselection_completed.json').exists() and len(processed)==162:break
        time.sleep(3)
    for x,p in folders.items():write(p/'completed.json',dict(status='COMPLETED',paths=len(indexes[x])))
if __name__=='__main__':main()
