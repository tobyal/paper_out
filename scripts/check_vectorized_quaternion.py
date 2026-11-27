"""Bitwise check of official pose LM with the vectorized unit-quaternion guard."""
import time
import numpy as np
import torch
from jrl.config import DEVICE
import jrl.math_utils as math
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.learning import refine_pose
from industrial_cppflow.quaternion_checks import vectorized_quaternion_checks
from industrial_cppflow.io import write_json
robot=jrl_robot('assets/assumption_robot/robot.urdf');torch.manual_seed(753)
limits=torch.tensor(robot.actuated_joints_limits,device=DEVICE,dtype=torch.float32)
q=limits[:,0]+(.2+.6*torch.rand((512,7),device=DEVICE))*(limits[:,1]-limits[:,0]);target=robot.forward_kinematics(q)
x=q+.1*torch.randn_like(q);original=math.quaternion_inverse
torch.cuda.synchronize();start=time.perf_counter();slow=refine_pose(robot,x.clone(),target,3);torch.cuda.synchronize();slow_seconds=time.perf_counter()-start
with vectorized_quaternion_checks():
    torch.cuda.synchronize();start=time.perf_counter();fast=refine_pose(robot,x.clone(),target,3);torch.cuda.synchronize();fast_seconds=time.perf_counter()-start
    assert torch.equal(math.quaternion_inverse(target[:,3:]),original(target[:,3:]))
    for invalid in [torch.tensor([[2.,0,0,0]],device=DEVICE),torch.zeros((1,4),device=DEVICE)]:
        try:math.quaternion_inverse(invalid)
        except RuntimeError:pass
        else:raise AssertionError('invalid norm was accepted')
assert math.quaternion_inverse is original
assert torch.equal(slow,fast),float((slow-fast).abs().max())
write_json('results/v3/vectorized_quaternion_check.json',dict(status='PASSED',samples=512,pose_steps=3,bitwise_equal=True,
    slow_seconds=slow_seconds,vectorized_seconds=fast_seconds,scope='synthetic diagnostic; shared GPU timing',upstream_modified=False))
print('BITWISE_EQUAL_POSE_LM',slow_seconds,fast_seconds)
