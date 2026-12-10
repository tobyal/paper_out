"""Exploratory alternative-tool rescue with unchanged process TCPs and fresh masks."""
import time
import numpy as np
from v52_rescue import TASKS,Evaluator,OUT
from v52_local import scores,polish,setup_base
from v51_cached_graph import inputs,search,SCALE
from v51_rail_probe import solutions
from v5_common import ROOT,read,write,load,sha
from industrial_cppflow.robot import jrl_robot,SerialRobot
from industrial_cppflow.geometry import pose_matrix,tool_poses
from industrial_cppflow.clearance_scene import ClearanceScene

def main():
    conf=read(OUT/'sensitivity_config.json')['translation_mm']
    jobs=[(k,t) for k in ['axial_envelope','plus_plate','minus_plate','eccentric_envelope'] for t in (TASKS if k=='axial_envelope' else TASKS[:2])]
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');scene=None
    for key,t in jobs:
        dst=OUT/'variant_paths'/key/t
        if (dst/'result.json').exists():continue
        dst.mkdir(exist_ok=True,parents=True);start=time.perf_counter()
        assert read(OUT/'wrist'/key/(t+'.json'))['witness'] is None
        row,q,mask,flags,_=inputs(t);d=load(ROOT/row['target']);orig=d['T_F_TCP']
        ref=tool_poses(d['target'],orig);tool=orig.copy();tool[:3,3]=np.asarray(conf[key])/1000
        limits=model.limits.copy();limits[0]=d['rail_limits_m'];fixed=model.joints[-1][2];offset=np.linalg.inv(tool)@np.linalg.inv(fixed)
        if scene is None:scene=ClearanceScene(robot,d['T_C_B0'],.020)
        setup_base(scene,d['T_C_B0']);ev=Evaluator(robot,scene)
        j0=read(ROOT/'results/v51/gap_distance'/(t+'.json'))['node']
        order=[j0]+[j for j in sorted(range(len(q[0])),key=lambda j:abs(j-j0)) if j!=j0]
        layers={};records=[];best_witness=None
        for j in order:
            target=pose_matrix(ref[j]);frame=target@offset;orig_q=q[flags[0,:,j],j]
            rails=np.unique(np.r_[limits[0],orig_q[:,0]]);rails=rails[np.linspace(0,len(rails)-1,min(len(rails),85),dtype=int)]
            # Seed local edges from the reachable side of the witness. Project on
            # the same relative TCP perturbation and carry compatible rail states.
            inherited=[];best=-201.;bq=None;accepted=[];all_states=list(solutions(frame,rails,limits))
            for h in [j-1,j+1]:
                if h not in layers:continue
                ss=layers[h][np.argsort(layers[h][:,0])]
                for s in ss[np.linspace(0,len(ss)-1,min(28,len(ss)),dtype=int)]:
                    actual=pose_matrix(robot.forward_kinematics_klampt(s[None])[0])@tool
                    adj=target@np.linalg.inv(pose_matrix(ref[h]))@actual@offset
                    for rail in np.clip(s[0]+np.array([-.012,0,.012]),*limits[0]):
                        c=solutions(adj,[rail],limits)
                        if len(c):inherited.append(c[np.argmin(np.max(np.abs(c-s)/SCALE,axis=1))])
            all_states+=inherited;scored=[]
            def keep(s,val):
                nonlocal best,bq
                if val>best:best,bq=val,s.copy()
                if val>20.00001:accepted.append(s.copy())
            for i,s in enumerate(all_states):
                val=scores(ev,s,ref[j],tool,limits);keep(s,val);scored.append((val,i))
            if len(accepted)<8:
                anchors=[]
                for val,i in sorted(scored,reverse=True):
                    if val<=-99:break
                    s=all_states[i]
                    if all(np.linalg.norm((s-a)/np.r_[.07,np.repeat(.5,6)])>1 for a in anchors):anchors.append(s)
                    if len(anchors)==6:break
                for s in anchors:
                    v,b,_=polish(ev,s,target,tool,ref[j],limits,fixed);keep(b,v)
            arr=np.unique(np.array(accepted).reshape(-1,7),axis=0);layers[j]=arr
            np.savez_compressed(dst/f'node_{j}.npz',q=arr,best_q=bq if best>-99 else np.empty(0))
            records.append(dict(node=j,examined=len(all_states),qualified=len(arr),best_mm=max(best,0.) if best>-99 else None))
            if not len(arr):break
        ratio=None;interval=None
        if len(layers)==len(ref) and all(map(len,layers.values())):
            k=max(map(len,layers.values()));Q=np.zeros((k,len(ref),7));V=np.zeros(Q.shape[:2],bool)
            for j,a in layers.items():Q[:len(a),j]=a;V[:len(a),j]=True
            _,ratio,path=search(Q,V)
            if ratio is not None and ratio<=1:
                np.savez_compressed(dst/'chain.npz',q=path,T_F_TCP=tool)
                interval=scene.verify_path(path)
        write(dst/'result.json',dict(task=t,config=key,script_sha256=sha(__file__),target_sha256=row['target_sha256'],records=records,ratio=ratio,interval=interval,seconds=time.perf_counter()-start))
        print(key,t,'layers',len(layers),'last',records[-1],'ratio',ratio,flush=True)
if __name__=='__main__':main()
