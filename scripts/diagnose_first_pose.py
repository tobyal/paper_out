"""Separate numerical follow-up of shared failures; never a reachability proof."""
import time
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed
from cppflow.data_types import Problem,Constraints
from industrial_cppflow.learning import load_solver,refine_pose
from industrial_cppflow.upstream_adapter import industrial_semantics
from industrial_cppflow.numeric_continuation import solve
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.evaluation import candidate_pose_errors
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.io import write_json,sha256

root=Path('results/v3/first_pose_diagnosis');root.mkdir(parents=True,exist_ok=True);rows=[]
for task in ['R11_W008','R11_W031','R21_W003']:
    out=root/task;out.mkdir(exist_ok=True)
    if (out/'metrics.json').exists():raise FileExistsError(out)
    set_seed(1);solver=load_solver('assets/assumption_robot/robot.urdf','checkpoints/abb_v2_capacity12_100k_seed0');robot=solver.robot
    path=Path('results/industrial_nominal/targets/tool_offset_0.59')/task/'target.npz'
    with np.load(path) as data:target=data['target'][:1];tool=data['T_F_TCP'];rail=data['rail_limits_m']
    robot._actuated_joint_limits=list(robot.actuated_joints_limits);robot._actuated_joint_limits[0]=tuple(rail)
    limits=np.array(robot.actuated_joints_limits);lim=torch.tensor(limits,device=DEVICE,dtype=torch.float32)
    robot.clamp_to_joint_limits=lambda q:q.clamp(lim[:,0]+1e-6,lim[:,1]-1e-6)
    T=torch.tensor(target,device=DEVICE,dtype=torch.float32)
    problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,task,'industrial_nominal',[],[],[],[])
    began=time.perf_counter()
    with industrial_semantics('kinematics_debug',lm_damping=.001):
        with tcp_frame(robot,problem,tool,True):
            original,detail=solve(robot,problem.target_path,175,50,first_steps=80);original=original[:,0]
            continued=refine_pose(robot,original.clone(),problem.target_path.repeat(175,1),320)
            set_seed(9917);uniform=lim[:,0]+torch.rand((1024,7),device=DEVICE)*(lim[:,1]-lim[:,0])
            broad=refine_pose(robot,uniform,problem.target_path.repeat(1024,1),400)
    records=[]
    for name,x in [('original175_step80',original),('same175_step400',continued),('uniform1024_step400',broad)]:
        q=x.cpu().numpy();repeated=np.repeat(target,len(q),axis=0)
        fk,pos,rot,finite=candidate_pose_errors(robot,q,repeated)
        position=np.linalg.norm(tool_poses(fk,tool)[:,:3]-tool_poses(repeated,tool)[:,:3],axis=1)*1000
        bounds=((q>=limits[:,0])&(q<=limits[:,1])).all(1);valid=(position<=.1)&(rot<=.1)&bounds
        inner=(position<=.075)&(rot<=.075)&bounds
        score=np.maximum(position/.1,rot/.1);best=int(np.argmin(score))
        records.append(dict(method=name,candidates=len(q),accepted_count=int(valid.sum()),inner_margin_count=int(inner.sum()),
            best_normalized_error=float(score[best]),best_position_mm=float(position[best]),best_rotation_deg=float(rot[best])))
        np.savez_compressed(out/(name+'.npz'),q=q,target=target,tcp_position_mm=position,rotation_deg=rot,valid=valid)
    result=dict(task_id=task,source_sha256=sha256(__file__),target_sha256=sha256(path),results=records,
        total_seconds=time.perf_counter()-began,scope='First target only, TCP numerical IK; no full-path or mathematical unreachability claim')
    write_json(out/'metrics.json',result);rows.append(result);print(result,flush=True)
write_json(root/'summary.json',dict(results=rows))
