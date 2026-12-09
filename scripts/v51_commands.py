"""Build independently traceable V5.1 replay commands for an eligible cached chain."""
import argparse, time
import numpy as np
import torch
from jrl.config import DEVICE
from cppflow.data_types import Problem, Constraints
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.geometry import tool_poses, slerp
from industrial_cppflow.evaluation import evaluate_path
from industrial_cppflow.learning import refine_pose
from industrial_cppflow.upstream_adapter import industrial_semantics
from industrial_cppflow.tcp_optimization import tcp_frame
from v51_cached_graph import NEW
from v5_common import ROOT, read, load, write, sha, population

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('task');parser.add_argument('path')
    args=parser.parse_args()
    task=args.task;source=ROOT/args.path
    out=NEW/'commands'/task
    row=next(r for r in population() if r['task']==task)
    data=load(ROOT/row['target'])
    assert sha(ROOT/row['target'])==row['target_sha256']
    robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
    robot._actuated_joint_limits=list(robot.actuated_joints_limits)
    robot._actuated_joint_limits[0]=tuple(data['rail_limits_m'])
    limits=np.array(robot.actuated_joints_limits)
    tool=data['T_F_TCP'];targets=tool_poses(data['target'],tool)
    original=load(source)['q'].astype(float)
    assert len(original)==len(targets)
    start=time.perf_counter()
    for factor in [1,2,4]:
        folder=out/('subdivide_'+str(factor));folder.mkdir(parents=True,exist_ok=True)
        commands=[original[0]];refs=[targets[0]];mapping=[[0,0]];nodes=[0]
        for i,(a,b) in enumerate(zip(original,original[1:])):
            count=max(1,int(np.ceil(np.max(np.abs(b-a)/np.r_[.002,np.repeat(np.deg2rad(.5),6)]))))*factor
            for j in range(1,count+1):
                t=j/count
                commands.append(a*(1-t)+b*t)
                refs.append(np.r_[targets[i,:3]*(1-t)+targets[i+1,:3]*t,slerp(targets[i,3:],targets[i+1,3:],t)])
                mapping.append([i,t])
            nodes.append(len(commands)-1)
        q=np.array(commands,dtype=np.float32);ref=np.array(refs)
        for steps in [0,80]:
            if steps:
                flange=tool_poses(ref,np.linalg.inv(tool))
                T=torch.tensor(flange,device=DEVICE,dtype=torch.float32)
                problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,task,'industrial_nominal',[],[],[],[])
                with industrial_semantics('kinematics_debug',lm_damping=.001),tcp_frame(robot,problem,tool):
                    fixed=refine_pose(robot,torch.as_tensor(q,device=DEVICE),problem.target_path,steps)
                q=fixed.cpu().numpy()
            actual=robot.forward_kinematics_klampt(q)
            m=evaluate_path(q,ref,tool_poses(actual,tool),limits,scene='kinematics_debug',prismatic_step_mm=2,revolute_step_deg=.5)
            coarse=evaluate_path(q[nodes],targets,tool_poses(actual[nodes],tool),limits,scene='kinematics_debug')
            version=folder/('lm_'+str(steps));version.mkdir(exist_ok=True)
            file=version/'reference.npz'
            np.savez_compressed(file,q=q,poses=actual,target=tool_poses(ref,np.linalg.inv(tool)),nominal_tcp_target=ref,joint_names=robot.actuated_joint_names,sample_mapping=mapping,node_indices=nodes,**{k:data[k] for k in ['T_F_TCP','T_C_B0','T_C_O','task_id','scope'] if k in data})
            elapsed=time.perf_counter()-start
            result=dict(task=task,accepted=bool(m['success'] and coarse['success'] and elapsed<=50),dense=m,original_nodes=coarse,seconds=elapsed,reference=str(file.relative_to(ROOT)),reference_sha256=sha(file),parent_path=str(source.relative_to(ROOT)),parent_sha256=sha(source),target_sha256=row['target_sha256'],script_sha256=sha(__file__),states=len(q),steps=steps,subdivision_factor=factor)
            write(version/'metrics.json',result)
            print(task,factor,steps,len(q),m['pos_err_mm']['max'],m['rot_err_deg']['max'],m['mjac_prismatic_mm'],m['mjac_revolute_deg'],result['accepted'],flush=True)
            if result['accepted']:
                write(out/'selected.json',result);return
            if elapsed>50:return
if __name__=='__main__':main()
