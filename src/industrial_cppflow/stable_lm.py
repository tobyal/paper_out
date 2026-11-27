"""Bounded, scaled pose LM with SO(3) logarithm and per-state backtracking.

Used only for the pose update inside official CppFlow alternating optimization.
The flow, graph recurrence and path differencing update remain intact.
"""
import torch
from jrl.math_utils import quaternion_product,quaternion_inverse


def pose_error(robot,x,target):
    actual=robot.forward_kinematics(x)
    relative=quaternion_product(target[:,3:],quaternion_inverse(actual[:,3:]))
    relative=relative/torch.linalg.vector_norm(relative,dim=1,keepdim=True)
    relative=relative*torch.where(relative[:,:1]<0,-1.,1.)
    v=relative[:,1:];length=torch.linalg.vector_norm(v,dim=1,keepdim=True)
    angle=2*torch.atan2(length,relative[:,:1].clamp_min(0.))
    rotation=v*torch.where(length>1e-8,angle/length.clamp_min(1e-12),2.)
    return torch.cat([rotation,target[:,:3]-actual[:,:3]],1).unsqueeze(2)


def stable_pose_step(problem,state,params,return_residual=False):
    robot=problem.robot;x=state.x;target=problem.target_path
    error=pose_error(robot,x,target);J=robot.jacobian(x).clone()
    weights=torch.tensor([params.alpha_rotation]*3+[params.alpha_position]*3,device=x.device,dtype=x.dtype)
    error=error*weights[None,:,None];J=J*weights[None,:,None]
    scale=torch.ones(robot.ndof,device=x.device,dtype=x.dtype);scale[robot.prismatic_joint_idxs]=.2
    Js=J*scale;lhs=Js.transpose(1,2)@Js+params.lm_lambda*torch.eye(robot.ndof,device=x.device,dtype=x.dtype)
    delta=(torch.linalg.solve(lhs,Js.transpose(1,2)@error).squeeze(2))*scale
    cap=torch.full_like(scale,.3);cap[robot.prismatic_joint_idxs]=.06
    delta=delta/torch.maximum((delta.abs()/cap).amax(1,keepdim=True),torch.ones((len(x),1),device=x.device,dtype=x.dtype))
    limits=torch.tensor(robot.actuated_joints_limits,device=x.device,dtype=x.dtype)
    best=x.clone();best_cost=error.square().sum((1,2))
    for fraction in [1.,.5,.25,.125,.0625,.03125]:
        trial=(x+fraction*delta).clamp(limits[:,0]+1e-6,limits[:,1]-1e-6)
        cost=(pose_error(robot,trial,target)*weights[None,:,None]).square().sum((1,2))
        improve=torch.isfinite(cost)&(cost<best_cost)
        best=torch.where(improve[:,None],trial,best);best_cost=torch.minimum(best_cost,torch.nan_to_num(cost,nan=float('inf')))
    return (best,J,error) if return_residual else best
