"""Independent FCL, URDF FK, and geometric-bound controls for V5.2 evidence."""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from v42_audit import AuditScene
from v52_wrist import perturbation
from v5_common import ROOT,read,write,load,sha,population
from industrial_cppflow.geometry import angular_distance,tool_poses
NEW=ROOT/'results/v52'

def wait_for(p):
    end=time.monotonic()+3600
    while not p.exists():
        if time.monotonic()>end:raise TimeoutError(p)
        time.sleep(2)
    return read(p)

def main():
    old=ROOT/'results/v51';conf=read(NEW/'sensitivity_config.json')['translation_mm']
    scene=AuditScene();random=np.random.default_rng(52)
    # Check the rigid-displacement bound with general rotations and translations.
    for _ in range(100):
        A=np.eye(4);B=np.eye(4);B[:3,:3]=Rotation.random(random_state=random).as_matrix();B[:3,3]=random.normal(size=3)
        pts=random.normal(size=(47,3));u=np.linalg.norm(pts,axis=1).max()
        assert 1000*np.linalg.norm(pts@B[:3,:3].T+B[:3,3]-pts,axis=1).max()<=perturbation(A,B,u)
    proved={p.stem for p in (old/'wrist').glob('*.json') if read(p)['blocked']}
    all_tasks={r['task']:r for r in population()};checks=[];qualified=0;worst_delta=0.
    assert [a for a,b in scene.pairs[:21:3]]==['base_link','link_1','link_2','link_3','link_4','link_5','link_6'] or [a for a,b in scene.pairs[:21:3]][-2:]==['link_5','link_6']
    for task in sorted({p.stem for p in (old/'wrist').glob('*.json')}-{'R11_W030'}):
        row=all_tasks[task];d=load(ROOT/row['target']);scene.base(d['T_C_B0']);orig=d['T_F_TCP'];ref=tool_poses(d['target'],orig)
        where=NEW/'adapt/nominal590'/task;res=wait_for(where/'result.json');items=[]
        for r in res['records']:
            j=r['node'];s=load(where/f'node_{j}.npz')['best_q']
            if len(s):items.append(('cached_or_rebranched',j,s,r['best_mm']))
        if task not in proved:
            folder=NEW/'local'/task;local=wait_for(folder/'result.json')
            for r in local['polish']:
                j=r['node'];items.append(('polished',j,load(folder/f'best_{j}.npz')['q'],r['after_mm']))
            e=load(folder/'extra.npz')
            for j in np.flatnonzero(e['valid'].any(0)):
                states=e['q'][e['valid'][:,j],j];actual=tool_poses(scene.robot.fk(states),orig)
                pe=np.linalg.norm(actual[:,:3]-ref[j,:3],axis=1)*1000;re=np.rad2deg(angular_distance(actual[:,3:],ref[j,3:]))
                limits=scene.robot.limits.copy();limits[0]=d['rail_limits_m']
                assert pe.max()<=.1+1e-8 and re.max()<=.1+1e-8 and ((states>=limits[:,0])&(states<=limits[:,1])).all()
                # Independent FCL on every unique added state, including propagated neighbours.
                for k,s in enumerate(states):
                    ds,h=scene.query(s)
                    assert not h.any() and ds[:42].min()>.020 and ds[42:].min()>0,(task,j,k,ds[:42].min())
                    qualified+=1
                checks.append(dict(task=task,node=int(j),role='all_added_states',n=len(states),max_position_mm=float(pe.max()),max_rotation_deg=float(re.max())))
        for role,j,s,reported in items:
            ds,h=scene.query(s);i=int(ds[:42].argmin());mm=1000*ds[i]
            fk=tool_poses(scene.robot.fk(s),orig)[0];pe=float(np.linalg.norm(fk[:3]-ref[j,:3])*1000);re=float(np.rad2deg(angular_distance(fk[3:],ref[j,3:])))
            assert pe<=.100001 and re<=.100001 and not h[42:].any(),(task,j,pe,re)
            diff=abs(min(mm,27)-reported);worst_delta=max(diff,worst_delta)
            assert diff<.02,(task,j,reported,mm)
            checks.append(dict(task=task,node=j,role=role,n=1,source_min_mm=float(1000*ds[:21].min()),lod_min_mm=float(1000*ds[21:42].min()),self_min_mm=float(1000*ds[42:].min()),closest_pair=list(scene.pairs[i]),surface='source' if i<21 else 'LOD',source_hit=bool(h[:21].any()),lod_hit=bool(h[21:42].any()),max_position_mm=pe,max_rotation_deg=re))
        write(NEW/'crosscheck_partial.json',checks);print(task,len(checks),qualified,flush=True)
    wrist=NEW/'wrist'
    for key in conf:
        assert len(list((wrist/key).glob('*.json')))==162
    got={p.stem for p in (wrist/'nominal590').glob('*.json') if read(p)['witness']}
    assert got==proved
    write(NEW/'crosscheck.json',dict(status='PASSED',records=checks,added_fcl_states=qualified,worst_clipped_distance_disagreement_mm=worst_delta,rigid_displacement_controls=100,baseline_certificate_tasks=len(proved),script_sha256=sha(__file__)))
if __name__=='__main__':main()
