"""Measure pose-LM batching overhead without using confirmation targets."""
from types import SimpleNamespace
import time
import torch
from jrl.config import DEVICE
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.io import write_json
from cppflow.optimization import levenberg_marquardt_only_pose
from cppflow.lm_hyper_parameters import ALT_LOSS_V2_1_POSE
robot=jrl_robot('assets/assumption_robot/robot.urdf');torch.manual_seed(925)
lim=torch.tensor(robot.actuated_joints_limits,device=DEVICE,dtype=torch.float32)
q=lim[:,0]+(.1+.8*torch.rand((4096,7),device=DEVICE))*(lim[:,1]-lim[:,0]);rows=[]
def measure(fn):
    torch.cuda.synchronize();start=time.perf_counter()
    for _ in range(3):result=fn()
    torch.cuda.synchronize();return (time.perf_counter()-start)/3,result
with torch.inference_mode():
    for n in [128,256,512,1024,2048,4096]:
        x=q[:n];target=robot.forward_kinematics(x+.01)
        problem=SimpleNamespace(robot=robot,target_path=target);state=SimpleNamespace(x=x)
        fk,_=measure(lambda:robot.forward_kinematics(x));jac,_=measure(lambda:robot.jacobian(x))
        step,output=measure(lambda:levenberg_marquardt_only_pose(problem,state,ALT_LOSS_V2_1_POSE))
        row=dict(batch=n,fk_seconds=fk,jacobian_seconds=jac,pose_step_seconds=step)
        rows.append(row);print(row,flush=True)
write_json('results/v3/pose_batch_profile.json',dict(rows=rows,scope='synthetic FK timing diagnostic on shared GPU; not a planner benchmark'))
