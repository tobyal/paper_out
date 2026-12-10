"""Prepare, replay externally, and geometrically check repaired local segments."""
import argparse
import numpy as np
from v5_common import ROOT,read,write,load,sha,population,clear
from industrial_cppflow.geometry import slerp,tool_poses
from industrial_cppflow.robot import SerialRobot
OUT=ROOT/'results/v52'
def prepare():
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    tasks={r['task']:r for r in population()};queue=[]
    for p in sorted((OUT/'local').glob('*/result.json')):
        task=p.parent.name;row=tasks[task];d=load(ROOT/row['target'])
        assert sha(ROOT/row['target'])==row['target_sha256']
        targets=tool_poses(d['target'],d['T_F_TCP'])
        for sg in read(p)['local_segments']:
            if not sg.get('interval',{}).get('passed'):continue
            j,h=sg['first'],sg['last'];stored=p.parent/f'segment_{j}_{h}.npz';s=load(stored)['q'];assert len(s)==2 and h==j+1
            key=f'{task}_{j}_{h}';folder=OUT/'segments'/key;folder.mkdir(parents=True,exist_ok=True);file=folder/'command.npz'
            tau=np.linspace(0,1,9);q=np.array([(1-t)*s[0]+t*s[1] for t in tau]);tgt=np.array([np.r_[targets[j,:3]*(1-t)+targets[h,:3]*t,slerp(targets[j,3:],targets[h,3:],t)] for t in tau])
            assert (abs(np.diff(q,axis=0))<=np.r_[.002,np.repeat(np.deg2rad(.5),6)]).all()
            if not file.exists():np.savez_compressed(file,q=q,poses=model.fk(q),nominal_tcp_target=tgt,T_C_B0=d['T_C_B0'],T_F_TCP=d['T_F_TCP'],joint_names=model.names,alpha=tau)
            else:
                a=load(file);assert np.array_equal(a['q'],q) and np.array_equal(a['nominal_tcp_target'],tgt)
            queue.append(dict(task=key,parent_task=task,first=j,last=h,reference=str(file.relative_to(ROOT)),reference_sha256=sha(file),target_sha256=row['target_sha256'],path_sha256=sha(stored),output=str((folder/'isaac').relative_to(ROOT)),capture_stride=0))
    assert len(queue)==3
    write(OUT/'segments/queue.json',dict(complete=True,tasks=queue))
def geometry(queue_path=OUT/'segments/queue.json'):
    from v42_audit import AuditScene,audit
    from v5_containment import ContainmentScene
    queue=read(queue_path)['tasks'];scene=AuditScene();checks=[]
    for r in queue:
        p=ROOT/r['reference'];folder=p.parent;assert sha(p)==r['reference_sha256']
        a=audit(scene,load(p),folder/'fcl',dict(key=r['task'],path=r['reference'],sha256=sha(p),audit_code_sha256=sha(ROOT/'scripts/v42_audit.py')))
        checks.append(dict(task=r['task'],reference_sha256=sha(p),geometry=clear(a),unresolved=a['unresolved_leaves'],lower_mm={k:v['interval_lower_mm'] for k,v in a['results'].items()},queries=a['queries']))
    del scene
    inc=ContainmentScene()
    for rec,r in zip(checks,queue):
        folder=(ROOT/r['reference']).parent
        rec['containment']=bool(inc.audit(folder/'fcl',folder/'containment')['passed']) if rec['geometry'] else None
    write(queue_path.parent/'geometry.json',checks)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('action',choices=['prepare','geometry']);a=p.parse_args()
    (prepare if a.action=='prepare' else geometry)()
