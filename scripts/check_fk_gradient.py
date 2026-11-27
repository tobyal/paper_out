"""Verify the auxiliary FK loss derivative against independent double FK."""
import numpy as np
import torch
from scipy.spatial.transform import Rotation
from jrl.config import DEVICE
from jrl.math_utils import quaternion_to_rotation_matrix
from industrial_cppflow.robot import jrl_robot,SerialRobot
from industrial_cppflow.io import write_json

urdf='assets/assumption_robot/robot.urdf';robot=jrl_robot(urdf);ind=SerialRobot(urdf)
truth=np.array([[1.2,.2,-.3,.6,.7,.5,-.9],[-1.,-.4,.1,-.3,.4,-.7,1.3]])
x_np=truth+np.array([.05,.1,-.1,.2,-.3,.15,.25]);target=ind.fk(truth)
x=torch.tensor(x_np,device=DEVICE,dtype=torch.float32,requires_grad=True)
y=torch.tensor(target,device=DEVICE,dtype=torch.float32);actual=robot.forward_kinematics(x,dtype=x.dtype)
x_np=x.detach().cpu().numpy().astype(np.float64);target=y.cpu().numpy().astype(np.float64)
loss=(4*(actual[:,:3]-y[:,:3]).square().sum(1)
      +.5*(quaternion_to_rotation_matrix(actual[:,3:])-quaternion_to_rotation_matrix(y[:,3:])).square().sum((1,2))).sum()
gradient=torch.autograd.grad(loss,x)[0].cpu().numpy()
def independent_loss(q):
    a=ind.fk(q);A=Rotation.from_quat(a[:,[4,5,6,3]]).as_matrix();B=Rotation.from_quat(target[:,[4,5,6,3]]).as_matrix()
    return (4*((a[:,:3]-target[:,:3])**2).sum(1)+.5*((A-B)**2).sum((1,2))).sum()
finite=np.zeros_like(x_np)
for i in range(len(x_np)):
    for j in range(7):
        plus=x_np.copy();minus=x_np.copy();plus[i,j]+=1e-6;minus[i,j]-=1e-6
        finite[i,j]=(independent_loss(plus)-independent_loss(minus))/2e-6
error=float(np.max(np.abs(gradient-finite)));assert error<3e-5,error
write_json('results/v3/fk_gradient_check.json',dict(status='PASSED',max_absolute_gradient_error=error,
    comparison='float32 training autograd through JRL quaternion FK vs independent float64 SerialRobot central finite difference',samples=2))
print('FK_GRADIENT_MAX_ERROR',error)
