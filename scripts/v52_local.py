"""Constrained branch polishing and local joint-continuity repair on nominal V5."""
import time
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from industrial_cppflow.geometry import pose_matrix,tool_poses,angular_distance
from industrial_cppflow.robot import jrl_robot,SerialRobot
from industrial_cppflow.clearance_scene import ClearanceScene
from v51_rail_probe import solutions
from v51_cached_graph import inputs,search,SCALE
from v52_rescue import TASKS,OUT,Evaluator
from v5_common import ROOT,read,write,load,sha

def setup_base(scene,base):
    inv=np.linalg.inv(base)
    for g in scene.geometries+scene.lod:g.setCurrentTransform(inv[:3,:3].T.ravel().tolist(),inv[:3,3].tolist())

def scores(ev,q,ref,tool,limits):
    if q is None or np.any(q<limits[:,0]) or np.any(q>limits[:,1]):return -200
    actual=tool_poses(ev.robot.forward_kinematics_klampt(q[None]),tool)
    p=np.linalg.norm(actual[0,:3]-ref[:3])*1000;r=np.rad2deg(angular_distance(actual[0,3:],ref[3:]))
    if p>.1 or r>.1:return -200
    return ev.clearance(q)[0]

def polish(ev,seed,tcp,tool,ref,limits,fixed):
    actual=pose_matrix(ev.robot.forward_kinematics_klampt(seed[None])[0])@tool
    v=np.r_[0.,(actual[:3,3]-tcp[:3,3])/.00009999,Rotation.from_matrix(actual[:3,:3]@tcp[:3,:3].T).as_rotvec()/np.deg2rad(.09999)]
    offset=np.linalg.inv(tool)@np.linalg.inv(fixed)
    best=scores(ev,seed,ref,tool,limits);bestq=seed.copy();trials=0
    def state(x):
        T=tcp.copy();T[:3,3]+=.00009999*x[1:4];T[:3,:3]=Rotation.from_rotvec(np.deg2rad(.09999)*x[4:7]).as_matrix()@tcp[:3,:3]
        qs=solutions(T@offset,[seed[0]+.04*x[0]],limits)
        if not len(qs):return None
        return qs[np.argmin(np.linalg.norm(qs[:,1:]-seed[1:],axis=1))]
    def record(x):
        nonlocal best,bestq,trials
        q=state(x);trials+=1
        if q is None:return -200.
        val=scores(ev,q,ref,tool,limits)
        if val>best:best,bestq=val,q.copy()
        return val
    lo=max(-4,(limits[0,0]-seed[0])/.04);hi=min(4,(limits[0,1]-seed[0])/.04)
    # Smooth active-pair epigraph on the branch. Distances use actual triangle
    # meshes and independent final FK tests; provisional states may exceed tolerance.
    ev.robot.set_klampt_robot_config(seed);kl=ev.robot._klampt_robot
    pairs=[(kl.link(n).geometry(),g) for n in ev.scene.names for g in ev.scene.geometries+ev.scene.lod if kl.link(n).geometry().withinDistance(g,.032)]
    if not pairs:return best,bestq,trials
    def constraints(x):
        q=state(x);g=[1.-x[1:4]@x[1:4],1.-x[4:7]@x[4:7]]
        if q is None:return np.r_[g,np.full(len(pairs),-50.)]
        ev.robot.set_klampt_robot_config(q)
        ds=[(0. if a.collides(b) else max(0.,a.distance(b).d)*1000)-x[7] for a,b in pairs]
        return np.r_[g,ds]
    for sl in [slice(1,4),slice(4,7)]:v[sl]/=max(np.linalg.norm(v[sl]),1)
    res=minimize(lambda x:-x[7],np.r_[v,np.clip(best,0,27)],method='SLSQP',bounds=[(lo,hi)]+[(-1,1)]*6+[(0,28)],constraints=[dict(type='ineq',fun=constraints)],callback=lambda x:record(x),options={'maxiter':28,'ftol':1e-7,'eps':2e-5})
    record(res.x);return best,bestq,trials

def main():
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');scene=None
    for task in TASKS:
        dest=OUT/'local'/task;dest.mkdir(exist_ok=True,parents=True)
        if (dest/'result.json').exists():continue
        start=time.perf_counter();row,q,valid,flags,_=inputs(task);data=load(ROOT/row['target']);tool=data['T_F_TCP']
        if scene is None:scene=ClearanceScene(robot,data['T_C_B0'],.020)
        setup_base(scene,data['T_C_B0']);ev=Evaluator(robot,scene);limits=model.limits.copy();limits[0]=data['rail_limits_m']
        ref=tool_poses(data['target'],tool);fixed=model.joints[-1][2];offset=np.linalg.inv(tool)@np.linalg.inv(fixed)
        base=OUT/'continuous'/task;summary=read(base/'summary.json');extras=[[] for _ in ref];stats=[]
        for j in summary['tested_nodes']:
            d=load(base/f'{j}.npz');extras[j].extend(d['qualified'])
            start_q=d['best_q'];before=read(base/f'{j}.json')['best_mm']
            if not len(start_q):continue
            best,bq,n=polish(ev,start_q,pose_matrix(ref[j]),tool,ref[j],limits,fixed)
            if best>20.00001:extras[j].append(bq)
            stats.append(dict(node=j,before_mm=before,after_mm=float(max(0,best)),iterations_evaluated=n))
            np.savez_compressed(dest/f'best_{j}.npz',q=bq)
        # Propagate neighbouring branch states in both directions. Preserving TCP
        # residual across nodes gives joint DP plausible locally continuous edges.
        region=set(summary['tested_nodes']);adj={jj for j in region for jj in [j-1,j+1] if 0<=jj<len(ref)}
        active=sorted(region|adj);projected=0;qualified=0
        for direction in [active,active[::-1]]:
            for j in direction:
                for prev in [j-1,j+1]:
                    if prev not in active:continue
                    seeds=np.concatenate([q[valid[:,prev],prev],np.asarray(extras[prev]).reshape(-1,7)])
                    if not len(seeds):continue
                    seeds=seeds[np.argsort(seeds[:,0])]
                    for s in seeds[np.unique(np.linspace(0,len(seeds)-1,min(7,len(seeds)),dtype=int))]:
                        actual=pose_matrix(ev.robot.forward_kinematics_klampt(s[None])[0])@tool
                        aim=pose_matrix(ref[j])@np.linalg.inv(pose_matrix(ref[prev]))@actual
                        for rail in np.clip(s[0]+np.array([-.012,0,.012]),*limits[0]):
                            branches=solutions(aim@offset,[rail],limits)
                            if not len(branches):continue
                            cand=branches[np.argmin(np.max(np.abs((branches-s)/SCALE),axis=1))]
                            projected+=1
                            if scores(ev,cand,ref[j],tool,limits)>20.00001:extras[j].append(cand);qualified+=1
        extra=[np.unique(np.asarray(e).reshape(-1,7),axis=0) for e in extras];k=max(map(len,extra))
        A=np.zeros((k,len(ref),7));V=np.zeros(A.shape[:2],bool)
        for j,e in enumerate(extra):A[:len(e),j]=e;V[:len(e),j]=True
        Q=np.concatenate([q,A]);M=np.concatenate([valid,V]);layers,ratio,path=search(Q,M)
        np.savez_compressed(dest/'extra.npz',q=A,valid=V);segments=[]
        for block in np.split(np.array([x for x in active if M[:,x].any()],dtype=int),np.where(np.diff([x for x in active if M[:,x].any()])!=1)[0]+1):
            if not len(block):continue
            ll,rr,pp=search(Q[:,block],M[:,block]);r=dict(first=int(block[0]),last=int(block[-1]),ratio=rr)
            if pp is not None and rr<=1 and len(block)>1:
                r['interval']=scene.verify_path(pp);np.savez_compressed(dest/f'segment_{block[0]}_{block[-1]}.npz',q=pp)
            segments.append(r)
        if ratio is not None and ratio<=1:np.savez_compressed(dest/'chain.npz',q=path)
        result=dict(task=task,script_sha256=sha(__file__),target_sha256=row['target_sha256'],polish=stats,projected=projected,qualified_projections=qualified,local_segments=segments,ratio=ratio,layers=layers,seconds=time.perf_counter()-start)
        write(dest/'result.json',result);print(task,[(s['node'],round(s['after_mm'],3)) for s in stats],segments,flush=True)
if __name__=='__main__':main()
