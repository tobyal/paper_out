"""Continuous branch and original-TCP tolerance search on missing V5.1 layers."""
from pathlib import Path
import time
import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation
from industrial_cppflow.robot import SerialRobot, jrl_robot
from industrial_cppflow.geometry import pose_matrix, tool_poses, angular_distance
from industrial_cppflow.clearance_scene import ClearanceScene
from v51_cached_graph import inputs,search,SCALE
from v51_rail_probe import solutions,bounded
from v5_common import ROOT,load,sha,read,write

OUT=ROOT/'results/v52'
OLD=ROOT/'results/v51'
TASKS=['R11_W009','R21_W044','R11_W043','R11_W006','R11_W048','R21_W020','R21_W041']
class Evaluator:
    def __init__(self,robot,scene):
        self.scene,self.robot=scene,robot
        self.count=0
    def clearance(self,q):
        self.robot.set_klampt_robot_config(q)
        kl=self.robot._klampt_robot
        # Cap the search objective above the acceptance margin. Preserve negative
        # merit for intersecting states to distinguish multiple obstructing pairs.
        for a,b in self.scene.pairs:
            if kl.link(a).geometry().collides(kl.link(b).geometry()):return -100.,False
        d=.027;hits=0
        for name in self.scene.names:
            link=kl.link(name).geometry()
            for g in self.scene.geometries+self.scene.lod:
                if not link.withinDistance(g,max(d,1e-8)):continue
                if link.collides(g):hits+=1;d=0.
                elif d>0:d=min(d,max(0.,link.distance(g).d))
        self.count+=1
        return (1000*d if not hits else -hits*.01),True

def unit_ball(x):
    return x/max(1.,np.linalg.norm(x))

def singular_candidates(frame,rail,limits):
    # At q5=0, q4+q6 is fixed. Obtain the shoulder/elbow solutions without
    # limiting the wrist, then split the residual roll across its permitted range.
    loose=limits.copy();loose[4:]=[-2*np.pi,2*np.pi]
    qs=solutions(frame,[rail],loose)
    out=[];nearest=180.
    for arm in np.unique(qs[:,:4].round(12),axis=0):
        _,a,b,c=arm
        R=Rotation.from_euler('ZY',[a,b+c]).inv()*Rotation.from_matrix(frame[:3,:3])
        tilt=np.degrees(np.arccos(np.clip(R.as_matrix()[0,0],-1,1)))
        nearest=min(nearest,tilt)
        if tilt>.11:continue
        w=R.as_quat();roll=2*np.arctan2(w[0],w[3])
        for add in range(-2,3):
            total=roll+2*np.pi*add
            lo=max(limits[4,0],total-limits[6,1]);hi=min(limits[4,1],total-limits[6,0])
            if lo<=hi:
                for wrist in np.linspace(lo,hi,9):out.append(np.r_[arm,wrist,0,total-wrist])
    return nearest,out

def run_node(task,j,data,cache,eligible,model,ev,folder):
    rng=np.random.default_rng(52+j)
    limits=model.limits.copy();limits[0]=data['rail_limits_m']
    T=pose_matrix(data['target'][j]);tool=data['T_F_TCP'];tcp=T@tool
    tip_to_link=np.linalg.inv(tool)@np.linalg.inv(model.joints[-1][2])
    frame=tcp@tip_to_link
    target=tool_poses(data['target'][j:j+1],tool)
    pool=cache[eligible[:,j],j]
    old=read(OLD/'gap_distance'/(task+'.json'))
    original_seeds=pool
    if j==old['node']:
        extra=load(OLD/'rail'/task/f'node_{j}.npz')['candidates']
        original_seeds=np.concatenate([pool,extra])
    bestq=None;best=-np.inf;good=[];calls=0;self_free=0;actual_err=None
    def check(q):
        nonlocal best,bestq,calls,self_free,actual_err
        calls+=1
        if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):return -200.
        tcp_actual=tool_poses(ev.robot.forward_kinematics_klampt(q[None,:]),tool)
        pe=float(np.linalg.norm(tcp_actual[0,:3]-target[0,:3])*1000)
        re=float(np.rad2deg(angular_distance(tcp_actual[:,3:],target[:,3:]))[0])
        if pe>.1 or re>.1:return -200.
        score,ok=ev.clearance(q);self_free+=int(ok)
        if ok and score>best:best,bestq,actual_err=score,q.copy(),[pe,re]
        if ok and score>20.00001:good.append(q.copy())
        return score
    started=time.perf_counter()
    # Keep the incumbent from the prior full-grid measurements. Score multiple
    # physically distinct branches in the saved pools before any perturbation.
    seeds=original_seeds[np.argsort(original_seeds[:,0])]
    sampled=seeds[np.unique(np.linspace(0,len(seeds)-1,min(46,len(seeds)),dtype=int))]
    if j==old['node'] and old['candidate_index'] is not None:
        sampled=np.vstack([original_seeds[old['candidate_index']],sampled])
    if j==old['node'] and (OLD/'fine_rail'/task/'result.json').exists():
        rep=read(OLD/'fine_rail'/task/'result.json')
        if rep['updated_index']>=0:
            sampled=np.vstack([load(OLD/'fine_rail'/task/'samples.npz')['q'][rep['updated_index']],sampled])
    scored=sorted([(check(s),i) for i,s in enumerate(sampled)],reverse=True)
    anchors=[]
    for _,i in scored:
        if all(np.linalg.norm((sampled[i]-a)/np.r_[.12,np.repeat(.65,6)])>1 for a in anchors):anchors.append(sampled[i])
        if len(anchors)==4:break
    def pose_for(v):
        A=tcp.copy()
        A[:3,3]+=.0000999*unit_ball(v[1:4])
        A[:3,:3]=Rotation.from_rotvec(np.deg2rad(.0999)*unit_ball(v[4:])).as_matrix()@tcp[:3,:3]
        return A@tip_to_link
    for anchor in anchors:
        def score(v):
            rail=np.clip(anchor[0]+v[0],*limits[0])
            qs=solutions(pose_for(v),[rail],limits)
            if not len(qs):return -200.
            return check(qs[np.linalg.norm((qs[:,1:]-anchor[1:]),axis=1).argmin()])
        # Continuous local rail optimization including a coarse branch excursion,
        # followed by directional searches in both bounded three-dimensional balls.
        v=np.zeros(7);score0=score(v)
        opt=minimize_scalar(lambda x:-score(np.r_[x,np.zeros(6)]),bounds=(max(limits[0,0]-anchor[0],-.22),min(limits[0,1]-anchor[0],.22)),method='bounded',options={'maxiter':16,'xatol':1e-5})
        if -opt.fun>score0:v[0]=opt.x;score0=-opt.fun
        for scale in [1.,.35,.08]:
            for direction in np.vstack([np.eye(7),rng.normal(size=(5,7))]):
                trials=[v+sign*direction*scale*np.r_[.025,np.ones(6)] for sign in [-1,1]]
                scores=[score(z) for z in trials];idx=int(np.argmax(scores))
                if scores[idx]>score0:score0=scores[idx];v=trials[idx]
    # Necessary alignment of the two X axes fixes the rail for a nonvertical and
    # nondegenerate desired x axis. Also minimize tilt around cached branch minima.
    ux,uy,uz=frame[:3,0];wx,wy,_=frame[:3,3]
    singular_rails=[s[0] for s in sorted(sampled,key=lambda q:abs(q[5]))[:4]]
    nominal_root=None
    if abs(uy)>1e-12:
        nominal_root=float(wx-wy*ux/uy)
        if limits[0,0]<=nominal_root<=limits[0,1]:singular_rails.append(nominal_root)
    minimum=180.;splits=0
    for rail in list(singular_rails):
        bounds=(max(limits[0,0],rail-.06),min(limits[0,1],rail+.06))
        res=minimize_scalar(lambda x:singular_candidates(frame,x,limits)[0],bounds=bounds,method='bounded',options={'maxiter':18})
        for x in [rail,res.x]:
            tilt,candidates=singular_candidates(frame,x,limits);minimum=min(minimum,tilt)
            for q in candidates:check(q);splits+=1
    unique=np.unique(np.array(good).reshape(-1,7),axis=0)
    np.savez_compressed(folder/f'{j}.npz',qualified=unique,best_q=bestq if bestq is not None else np.empty(0))
    result=dict(node=int(j),tested=calls,pose_valid_and_self_free=self_free,best_mm=min(27.,max(0.,best)) if bestq is not None else None,capped_at_mm=27,
                qualified=len(unique),best_pose_errors=actual_err,singular_min_examined_deg=minimum,singular_splits_tested=splits,
                nominal_singular_rail_m=nominal_root,seconds=time.perf_counter()-started)
    write(folder/f'{j}.json',result)
    print(task,j,result['best_mm'],len(unique),round(result['seconds'],2),flush=True)
    return result

def main():
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');scene=None
    for task in TASKS:
        row,q,valid,flags,provenance=inputs(task);d=load(ROOT/row['target'])
        if scene is None:scene=ClearanceScene(robot,d['T_C_B0'],.020)
        inv=np.linalg.inv(d['T_C_B0'])
        for g in scene.geometries+scene.lod:g.setCurrentTransform(inv[:3,:3].T.ravel().tolist(),inv[:3,3].tolist())
        ev=Evaluator(robot,scene);folder=OUT/'continuous'/task;folder.mkdir(parents=True,exist_ok=True)
        gaps=np.flatnonzero(~valid.any(0));critical=read(OLD/'gap_distance'/(task+'.json'))['node']
        # For the three local repair requests examine every missing layer. For
        # others test the prior bottleneck first and extend only if it opens.
        order=[critical]+[int(j) for j in gaps if j!=critical]
        for j in order:
            p=folder/f'{j}.json'
            result=read(p) if p.exists() else run_node(task,j,d,q,flags[0],model,ev,folder)
            if not result['qualified'] and task not in TASKS[:3]:break
        local={int(p.stem):load(p)['qualified'] for p in folder.glob('*.npz') if p.stem.isdigit()}
        extra=max(map(len,local.values()),default=0)
        added=np.zeros((extra,q.shape[1],7));allowed=np.zeros(added.shape[:2],bool)
        for j,rows in local.items():
            added[:len(rows),j]=rows;allowed[:len(rows),j]=True
        Q=np.concatenate([q,added]);mask=np.concatenate([valid,allowed])
        layers,ratio,path=search(Q,mask)
        if path is not None:np.savez_compressed(folder/'chain.npz',q=path)
        write(folder/'summary.json',dict(task=task,source_sha256=sha(__file__),target_sha256=row['target_sha256'],original_gaps=gaps.tolist(),tested_nodes=sorted(local),local_qualified=sum(map(len,local.values())),remaining_gaps=[l['node'] for l in layers if not l['candidates']],layers=layers,ratio=ratio,provenance=provenance))
if __name__=='__main__':main()
