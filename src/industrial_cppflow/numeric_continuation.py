"""Multi-start numerical TCP IK with physical continuation bounds, no learning/DP."""
import time
from types import SimpleNamespace
import numpy as np


def solve(robot,target,k,budget,first_steps=80,next_steps=20):
    import torch
    from cppflow.optimization import levenberg_marquardt_only_pose
    from cppflow.lm_hyper_parameters import ALT_LOSS_V2_1_POSE
    limit=torch.as_tensor(robot.actuated_joints_limits,device=target.device,dtype=target.dtype)
    delta=torch.tensor([.02]+[np.deg2rad(7)]*(robot.ndof-1),device=target.device,dtype=target.dtype)
    q=limit[:,0]+torch.rand((k,robot.ndof),device=target.device)*(limit[:,1]-limit[:,0])
    paths=[];alive=torch.ones(k,device=q.device,dtype=torch.bool);started=time.perf_counter();steps=[]
    def valid(x,pose):
        actual=robot.forward_kinematics(x)
        pos=torch.linalg.vector_norm(actual[:,:3]-pose[:3],dim=1)
        aq=actual[:,3:]/torch.linalg.vector_norm(actual[:,3:],dim=1,keepdim=True)
        tq=pose[3:]/torch.linalg.vector_norm(pose[3:]);aq=aq*torch.where((aq*tq).sum(1)<0,-1.,1.)[:,None]
        rot=4*torch.atan2(torch.linalg.vector_norm(aq-tq,dim=1),torch.linalg.vector_norm(aq+tq,dim=1))
        return (pos<=.000075)&(rot<=np.deg2rad(.075))&torch.isfinite(x).all(1)
    with torch.inference_mode():
        for i,pose in enumerate(target):
            lo=limit[:,0]+1e-6 if i==0 else torch.maximum(limit[:,0]+1e-6,q-delta*.99999)
            hi=limit[:,1]-1e-6 if i==0 else torch.minimum(limit[:,1]-1e-6,q+delta*.99999)
            problem=SimpleNamespace(robot=robot,target_path=pose[None].expand(k,-1))
            for step in range(first_steps if i==0 else next_steps):
                done=valid(q,pose)
                if bool((done|~alive).all()) and i>0:break
                proposed=levenberg_marquardt_only_pose(problem,SimpleNamespace(x=q),ALT_LOSS_V2_1_POSE)
                proposed=proposed.clamp(lo,hi)
                q=torch.where((done|~alive)[:,None],q,proposed)
                if time.perf_counter()-started>budget:break
            alive&=valid(q,pose);paths.append(q.clone());steps.append(step+1)
            if time.perf_counter()-started>budget or not bool(alive.any()):break
        completed=len(paths)
        while len(paths)<len(target):paths.append(q.clone())
    return torch.stack(paths,1),dict(completed_waypoints=completed,total_waypoints=len(target),
        surviving_chains=int(alive.sum()) if completed==len(target) else 0,iterations_per_waypoint=steps,
        initialization_count=k,continuity_bounds_m_rad=delta.cpu().tolist())
