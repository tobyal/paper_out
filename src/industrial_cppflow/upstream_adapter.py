"""Scoped industrial corrections; the pinned upstream source is never modified.

Retains official latent sampling, graph recurrence/penalties, alternating pose /
continuity / collision LM. Corrects bounded joint deltas and terminal flange
Jacobian (robot.py). Kinematic debug explicitly disables collision constraints.
"""
from contextlib import contextmanager
import sys
import numpy as np


@contextmanager
def industrial_semantics(scene, observer=None, lm_damping=None, fixed_rail_value=None):
    import torch
    import cppflow.search as search
    import cppflow.optimization as opt
    import cppflow.optimization_utils as ou
    import cppflow.planners
    import cppflow.data_type_utils
    import cppflow.evaluation_utils
    import cppflow.data_types
    import cppflow.lm_hyper_parameters
    if scene not in ('kinematics_debug','self_only','vehicle_env'):raise ValueError(scene)
    saved=[]
    def patch(obj,key,value):
        saved.append((obj,key,getattr(obj,key)));setattr(obj,key,value)
    def changes(x):return x[1:]-x[:-1]
    def mjacs(q,robot,prismatic_joint_scaling=5.):
        d=(q[:,1:].unsqueeze(1)-q[:,:-1].unsqueeze(0)).abs()
        d[:,:,:,robot.prismatic_joint_idxs]*=prismatic_joint_scaling
        return d.max(3).values
    def clamp(robot,x,verbosity=0):
        # Inset is below physical accuracy threshold; avoids float32 rounding
        # the exact documented bound outward. Validation still uses exact bounds.
        lim=torch.as_tensor(robot.actuated_joints_limits,device=x.device,dtype=x.dtype)
        result=x.clamp(lim[:,0]+1e-6,lim[:,1]-1e-6)
        if fixed_rail_value is not None:result[...,0]=fixed_rail_value
        return result
    original_valid=opt.x_is_valid
    def valid(*args,**kwargs):
        result=original_valid(*args,**kwargs)
        problem=args[0];x=args[3]
        if observer is not None:
            ok=observer(x,'LM')
            if not ok:return None,None,result[2]
        return result
    modules=[m for name,m in list(sys.modules.items()) if name.startswith('cppflow.') and m]
    for m in modules:
        if hasattr(m,'angular_changes'):patch(m,'angular_changes',changes)
        if hasattr(m,'angular_subtraction'):patch(m,'angular_subtraction',lambda a,b:a-b)
        if hasattr(m,'clamp_to_joint_limits'):patch(m,'clamp_to_joint_limits',clamp)
        if scene=='kinematics_debug':
            for key in ('SELF_COLLISIONS_IGNORED','ENV_COLLISIONS_IGNORED'):
                if hasattr(m,key):patch(m,key,True)
    if scene=='kinematics_debug':
        for params in (opt.ALT_LOSS_V2_1_DIFF,opt.ALT_LOSS_V2_1_POSE):
            for key in ('use_self_collisions','use_env_collisions'):patch(params,key,False)
    if lm_damping is not None:
        if lm_damping<=0:raise ValueError('LM damping must be positive')
        for params in (opt.ALT_LOSS_V2_1_DIFF,opt.ALT_LOSS_V2_1_POSE):patch(params,'lm_lambda',lm_damping)
    patch(search,'_get_mjacs',mjacs);patch(opt,'x_is_valid',valid)
    try:yield
    finally:
        for obj,key,value in reversed(saved):setattr(obj,key,value)


def physical_dp(robot,candidates,self_collision,env_collision):
    """Official DP recurrence with physical deltas; original 5 rad/m scaling."""
    from cppflow.search import dp_search
    return dp_search(robot,candidates,self_collision,env_collision,use_cuda=True,verbosity=0)


def make_sampler(solver,k,budget):
    from cppflow.planners import Planner
    from cppflow.data_types import PlannerSettings
    # Inject trained ABB network, never invoke upstream's mocked random network.
    sampler=object.__new__(Planner)
    sampler._ikflow_solver=solver;sampler._network_width=solver.network_width
    sampler._ikflow_model_name='abb-trained-official-ikflow'
    sampler._cfg=PlannerSettings(k=k,tmax_sec=budget,anytime_mode_enabled=True,verbosity=0)
    return sampler
