"""Test cached chains or derive constant-branch seeds from nearby free pool nodes."""
import argparse,time
import numpy as np
import torch
from jrl.config import DEVICE
from cppflow.data_types import Problem, Constraints
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.learning import refine_pose
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.upstream_adapter import industrial_semantics
from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.evaluation import evaluate_path
from v51_cached_graph import inputs, search, SCALE, NEW
from v5_common import ROOT, read, write, sha, load

def choose_seeds(q, valid, limit=40):
    # Include configurations nearest each hole, covering the redundancy range.
    free=valid.any(0)
    edges=np.flatnonzero(free & (~np.roll(free,1) | ~np.roll(free,-1)))
    anchors=np.unique(np.r_[edges,np.flatnonzero(free)[::max(1,free.sum()//4)]])
    if not len(anchors):return np.empty((0,7))
    seeds=[]
    for j in anchors:
        states=q[valid[:,j],j]
        order=np.argsort(states[:,0])
        seeds.extend(states[order[np.linspace(0,len(order)-1,min(len(order),limit),dtype=int)]])
    return np.unique(seeds,axis=0)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['direct','anchor'])
    parser.add_argument('tasks',nargs='+')
    a=parser.parse_args()
    robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
    scene=None
    for task in a.tasks:
        row,q,valid,_,pools=inputs(task)
        data=load(ROOT/row['target']);target=data['target'];tool=data['T_F_TCP'];tcp=tool_poses(target,tool)
        robot._actuated_joint_limits=list(robot.actuated_joints_limits)
        robot._actuated_joint_limits[0]=tuple(data['rail_limits_m'])
        limits=np.asarray(robot.actuated_joints_limits)
        if scene is None:scene=ClearanceScene(robot,data['T_C_B0'],.020)
        transform=np.linalg.inv(data['T_C_B0'])
        for geom in scene.geometries+scene.lod:geom.setCurrentTransform(transform[:3,:3].T.ravel().tolist(),transform[:3,3].tolist())
        scene.state(np.mean(limits,axis=1));scene.distances(np.mean(limits,axis=1))
        folder=NEW/a.mode/task;folder.mkdir(parents=True,exist_ok=True)
        if (folder/'result.json').exists():continue
        start=time.perf_counter();budget=50.;deadline=start+budget
        result=dict(task=task,mode=a.mode,budget_s=budget,source_sha256=sha(__file__),target_sha256=row['target_sha256'],pools=pools)
        if a.mode=='anchor':
            seeds=choose_seeds(q,valid)
            T=torch.tensor(target,device=DEVICE,dtype=torch.float32)
            problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,task,'industrial_nominal',[],[],[],[])
            added=[];masks=[];counts=[]
            # Round-robin over the ordered seed list; fixed 16 seeds per batch.
            seeds=seeds[np.random.default_rng(1).permutation(len(seeds))]
            for section in range(0,len(seeds),16):
                if time.perf_counter()>=deadline:break
                batch=seeds[section:section+16]
                seed=torch.tensor(batch,device=DEVICE)[:,None,:].expand(-1,len(target),-1).reshape(-1,7).clone()
                with industrial_semantics('kinematics_debug',lm_damping=.001),tcp_frame(robot,problem,tool):
                    refined=refine_pose(robot,seed,problem.target_path.repeat(len(batch),1),40)
                lim=torch.as_tensor(limits,device=DEVICE,dtype=refined.dtype)
                Q=refined.clamp(lim[:,0]+1e-6,lim[:,1]-1e-6).cpu().numpy()
                fk=robot.forward_kinematics_klampt(Q)
                from industrial_cppflow.geometry import angular_distance
                pose=tool_poses(fk,tool);ref=np.tile(tcp,(len(batch),1))
                eligible=(np.linalg.norm(pose[:,:3]-ref[:,:3],axis=1)<=.0001)&(np.rad2deg(angular_distance(pose[:,3:],ref[:,3:]))<=.1)&((Q>=limits[:,0])&(Q<=limits[:,1])).all(1)
                allowed=np.zeros(len(Q),bool)
                for i in np.flatnonzero(eligible):
                    if time.perf_counter()>=deadline:break
                    sc,ec,_=scene.state(Q[i]);allowed[i]=not(sc or ec)
                added.append(Q.reshape(len(batch),-1,7));masks.append(allowed.reshape(len(batch),-1));counts.append(int(eligible.sum()))
                if np.all(np.concatenate([valid,*masks]).any(0)):break
            if added:
                extra=np.concatenate(added);extra_mask=np.concatenate(masks)
                np.savez_compressed(folder/'refined_candidates.npz',q=extra,clear=extra_mask,seed=seeds[:len(extra)])
                q=np.concatenate([q,extra]);valid=np.concatenate([valid,extra_mask])
                result.update(refined_seeds=len(extra),additional_clear=int(extra_mask.sum()),eligible_before_collision=sum(counts))
        layers,ratio,path=search(q,valid)
        result.update(gaps=[r['node'] for r in layers if not r['candidates']],ratio=ratio,passed=False)
        if ratio is not None and ratio<=1:
            actual=robot.forward_kinematics_klampt(path)
            m=evaluate_path(path,tcp,tool_poses(actual,tool),limits,scene='kinematics_debug')
            interval=scene.verify_path(path,deadline=deadline) if m['success'] else None
            result.update(kinematics=m,interval=interval,passed=bool(m['success'] and interval['passed'] and time.perf_counter()<=deadline))
            np.savez_compressed(folder/'path.npz',q=path,actual=actual,**{k:data[k] for k in ['target','task_id','scope','T_C_B0','T_C_O','T_F_TCP','original_sample_indices'] if k in data})
        result['seconds']=time.perf_counter()-start
        write(folder/'result.json',result);print(task,a.mode,result['passed'],result['gaps'],ratio,result['seconds'],flush=True)
if __name__=='__main__':main()
