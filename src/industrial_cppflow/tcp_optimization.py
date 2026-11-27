"""Scoped TCP kinematics for the official CppFlow optimizer."""
from contextlib import contextmanager
import numpy as np


@contextmanager
def tcp_frame(robot,problem,tool,enabled=True):
    """Use the same rigid TCP in residuals/Jacobians and independent acceptance.

    Sampling still conditions on flange targets. No change to physical frames,
    saved targets, mesh transforms, or Klampt validation FK.
    """
    if not enabled or np.array_equal(tool,np.eye(4)):
        yield;return
    import torch
    from jrl.math_utils import quaternion_to_rotation_matrix,rotation_matrix_to_quaternion
    old_fk=robot.forward_kinematics;old_jac=robot.jacobian;old_target=problem.target_path
    def convert(poses):
        t=torch.as_tensor(tool,device=poses.device,dtype=poses.dtype)
        R=quaternion_to_rotation_matrix(poses[:,3:])
        return torch.cat([poses[:,:3]+R@t[:3,3],rotation_matrix_to_quaternion(R@t[:3,:3])],1)
    def fk(*args,**kwargs):
        result=old_fk(*args,**kwargs)
        return convert(result) if result.ndim==2 and result.shape[1]==7 else result
    def jac(x,*args,**kwargs):
        J=old_jac(x,*args,**kwargs).clone();flange=old_fk(x)
        R=quaternion_to_rotation_matrix(flange[:,3:])
        offset=R@torch.as_tensor(tool[:3,3],device=x.device,dtype=x.dtype)
        J[:,3:]+=torch.cross(J[:,:3].transpose(1,2),offset[:,None,:].expand(-1,robot.ndof,-1),dim=2).transpose(1,2)
        return J
    robot.forward_kinematics=fk;robot.jacobian=jac;problem.target_path=convert(old_target)
    try:yield
    finally:robot.forward_kinematics=old_fk;robot.jacobian=old_jac;problem.target_path=old_target
