"""Integration checks for the actual industrial corrections, remote GPU environment."""
import os
from pathlib import Path
import numpy as np
import pytest
pytestmark=pytest.mark.skipif(os.environ.get('RUN_UPSTREAM_TESTS')!='1',reason='requires pinned remote upstream environment')

def test_physical_dp_and_patch_restoration():
    import torch
    from types import SimpleNamespace
    from jrl.config import DEVICE
    import cppflow.search as search
    from industrial_cppflow.upstream_adapter import industrial_semantics,physical_dp
    old=search._get_mjacs
    robot=SimpleNamespace(actuated_joints_limits=[[-10,10],[-10,10]],prismatic_joint_idxs=[0],revolute_joint_idxs=[1],has_prismatic_joints=True)
    # Only one candidate, known differences: rail 2pi metres and bounded
    # revolute 718 degrees must remain physical, never wrap to zero/2 degrees.
    q=torch.tensor([[[0.,np.deg2rad(-359)],[2*np.pi,np.deg2rad(359)]]],device=DEVICE,dtype=torch.float32)
    with industrial_semantics('kinematics_debug'):
        edges=search._get_mjacs(q,robot)
        assert edges.item()==pytest.approx(2*np.pi*5,rel=1e-6)
        result=physical_dp(robot,q,torch.zeros((1,2),device=DEVICE),torch.zeros((1,2),device=DEVICE))
        torch.testing.assert_close(result,q[0])
    assert search._get_mjacs is old

def test_rotated_terminal_flange_jacobian():
    import torch
    from jrl.config import DEVICE
    from industrial_cppflow.robot import jrl_robot,SerialRobot
    path=Path(__file__).resolve().parents[1]/'assets/assumption_robot/robot.urdf'
    r=jrl_robot(path);independent=SerialRobot(path)
    q=np.array([[1.2,.2,-.3,.6,.7,.5,-.9],[-1.,-.4,.1,-.3,.4,-.7,1.3]])
    actual=r.jacobian(torch.tensor(q,device=DEVICE,dtype=torch.float32)).cpu().numpy()
    expected=np.array([independent.jacobian(row)[[3,4,5,0,1,2]] for row in q])
    np.testing.assert_allclose(actual,expected,atol=1e-6)


def test_damping_and_fixed_rail_are_scoped():
    import torch
    from types import SimpleNamespace
    from jrl.config import DEVICE
    import cppflow.optimization as opt
    from industrial_cppflow.upstream_adapter import industrial_semantics
    damping=opt.ALT_LOSS_V2_1_POSE.lm_lambda;clamp=opt.clamp_to_joint_limits
    robot=SimpleNamespace(actuated_joints_limits=[[1.,3.5],[-2.,2.]])
    with industrial_semantics('kinematics_debug',lm_damping=.001,fixed_rail_value=1.):
        assert opt.ALT_LOSS_V2_1_POSE.lm_lambda==.001
        q=opt.clamp_to_joint_limits(robot,torch.tensor([[2.,4.]],device=DEVICE))
        assert q[0,0].item()==1.
        assert q[0,1].item()<2.
    assert opt.ALT_LOSS_V2_1_POSE.lm_lambda==damping
    assert opt.clamp_to_joint_limits is clamp
