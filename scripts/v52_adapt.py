"""Transfer cached rail values to exact IK for fixed original TCP targets and each tested tool."""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from v52_local import setup_base,scores,polish
from v52_rescue import Evaluator,OUT,TASKS
from v51_cached_graph import inputs,search
from v51_rail_probe import solutions
from v5_common import ROOT,read,load,sha,write,population
from industrial_cppflow.robot import SerialRobot,jrl_robot
from industrial_cppflow.geometry import pose_matrix,tool_poses
from industrial_cppflow.clearance_scene import ClearanceScene

def main():
    conf=read(OUT/'sensitivity_config.json')['translation_mm']
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');scene=None
    fixed=model.joints[-1][2]
    historical=ROOT/'results/v51'
    proofs={p.stem:read(p) for p in (historical/'wrist').glob('*.json') if read(p)['blocked']}
    jobs=[('nominal590',t) for t in TASKS+sorted(proofs)]
    for key,task in jobs:
        dest=OUT/'adapt'/key/task
        if (dest/'result.json').exists():
            assert read(dest/'result.json')['script_sha256']==sha(__file__)
            if key=='nominal590' and task in proofs:
                for variant in conf:
                    p=OUT/'wrist'/variant/(task+'.json')
                    if variant!=key and p.exists() and read(p)['witness'] is None:jobs.append((variant,task))
            continue
        base,q,valid,flags,_=inputs(task);d=load(ROOT/base['target']);limits=model.limits.copy();limits[0]=d['rail_limits_m']
        if scene is None:scene=ClearanceScene(robot,d['T_C_B0'],.020)
        setup_base(scene,d['T_C_B0']);ev=Evaluator(robot,scene);start=time.perf_counter();dest.mkdir(parents=True,exist_ok=True)
        original=d['T_F_TCP'];tool=original.copy();tool[:3,3]=np.asarray(conf[key])/1000
        ref=tool_poses(d['target'],original);offset=np.linalg.inv(tool)@np.linalg.inv(fixed)
        if task in proofs:j0=min(proofs[task]['nodes'],key=lambda a:a['link6_upper_mm'])['node']
        else:j0=read(historical/'gap_distance'/(task+'.json'))['node']
        nodes=[j0]
        if key!='nominal590':nodes+=[int(i) for i in sorted(range(len(ref)),key=lambda x:(valid[:,x].sum(),abs(x-j0))) if i!=j0]
        records=[];allowed={}
        for j in nodes:
            tcp=pose_matrix(ref[j]);orig=q[flags[0,:,j],j]
            # Include all cached eligible redundancies, endpoints, and each neighbouring
            # midpoint; this follows the learned/analytic distributions in the three pools.
            rails=np.unique(np.r_[limits[0],orig[:,0]])
            rails=np.unique(np.r_[rails,(rails[1:]+rails[:-1])/2])
            inherited=key=='nominal590' and task in proofs
            states=orig if inherited else solutions(tcp@offset,rails,limits)
            values=[];free=[];stored=[];best=-201.;bq=None
            def add(state,val):
                nonlocal best,bq
                if val>best:best,bq=val,state.copy()
                if val>20.00001:free.append(state.copy())
            for s in states:
                val=scores(ev,s,ref[j],tool,limits);values.append(val);add(s,val)
            # Translate and rotate the feasible manifold, then optimize active mesh pairs.
            if not inherited:
                anchors=[]
                for i in np.argsort(values)[::-1]:
                    s=states[i]
                    if values[i]<=-99:continue
                    if all(np.linalg.norm((s-a)/np.r_[.08,np.repeat(.42,6)])>1 for a in anchors):anchors.append(s)
                    if len(anchors)==8:break
                for s in anchors:
                    score,beststate,count=polish(ev,s,tcp,tool,ref[j],limits,fixed)
                    add(beststate,score)
                if key=='nominal590':
                    p=OUT/'continuous'/task/f'{j}.npz';s=load(p)['best_q']
                    if len(s):add(s,scores(ev,s,ref[j],tool,limits))
            qualified=np.unique(np.array(free).reshape(-1,7),axis=0)
            allowed[j]=qualified
            np.savez_compressed(dest/f'node_{j}.npz',best_q=np.empty(0) if best<=-99 else bq,qualified=qualified)
            records.append(dict(node=j,rail_values=0 if inherited else len(rails),tested_initial=len(states),qualified=len(qualified),best_mm=max(0.,best) if best>-99 else None,positive_extent_limit_mm=27,role='three original cached pools' if inherited else 'branch search and constrained polishing'))
            if not len(qualified):break
        ratio=None;chain=None
        if len(allowed)==len(ref) and all(map(len,allowed.values())):
            k=max(map(len,allowed.values()));Q=np.zeros((k,len(ref),7));M=np.zeros(Q.shape[:2],bool)
            for j,x in allowed.items():Q[:len(x),j]=x;M[:len(x),j]=True
            _,ratio,chain=search(Q,M)
            if ratio<=1:np.savez_compressed(dest/'chain.npz',q=chain)
        write(dest/'result.json',dict(task=task,config=key,target_sha256=base['target_sha256'],tool_mm=conf[key],script_sha256=sha(__file__),records=records,ratio=ratio,seconds=time.perf_counter()-start))
        print(key,task,records[-1],ratio,flush=True)
        if key=='nominal590' and task in proofs:
            # The screen is independent. Only start alternative planning after this
            # task has a saved result for the full set of model configurations.
            for variant in conf:
                if variant==key:continue
                path=OUT/'wrist'/variant/(task+'.json')
                deadline=time.monotonic()+3600
                while not path.exists():
                    if time.monotonic()>deadline:raise TimeoutError(path)
                    time.sleep(2)
                if read(path)['witness'] is None:jobs.append((variant,task))
if __name__=='__main__':main()
