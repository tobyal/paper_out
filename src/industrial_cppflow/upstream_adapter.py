"""Scoped industrial corrections; the pinned upstream source is never modified.

Retains official latent sampling, graph recurrence/penalties, alternating pose /
continuity / collision LM. Corrects bounded joint deltas and terminal flange
Jacobian (robot.py). Kinematic debug explicitly disables collision constraints.
"""
from contextlib import contextmanager
import sys
import numpy as np


@contextmanager
def industrial_semantics(scene, observer=None, lm_damping=None, fixed_rail_value=None,stable_pose=False):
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
    original_full=opt.levenberg_marquardt_full
    def full_with_short_path_anchors(problem,state,params,*args,**kwargs):
        # Upstream anchors four configurations at each end and asserts 2*k<n.
        # Preserve the original objective exactly whenever that domain holds.
        if not params.use_virtual_configs or 2*params.n_virtual_configs<len(state.x):
            return original_full(problem,state,params,*args,**kwargs)
        count=params.n_virtual_configs;enabled=params.use_virtual_configs
        try:
            params.n_virtual_configs=max(0,(len(state.x)-1)//2)
            params.use_virtual_configs=params.n_virtual_configs>0
            return original_full(problem,state,params,*args,**kwargs)
        finally:
            params.n_virtual_configs=count;params.use_virtual_configs=enabled
    patch(opt,'levenberg_marquardt_full',full_with_short_path_anchors)
    if stable_pose:
        from .stable_lm import stable_pose_step
        patch(opt,'levenberg_marquardt_only_pose',stable_pose_step)
    from .quaternion_checks import vectorized_quaternion_checks
    try:
        with vectorized_quaternion_checks():yield
    finally:
        for obj,key,value in reversed(saved):setattr(obj,key,value)


def physical_dp(robot,candidates,self_collision,env_collision):
    """Official bottleneck recurrence, streamed over time and destination rows.

    Preserves upstream penalties, tie breaking and the V2 physical joint deltas.
    The previous K*K*(N-1)*DOF temporary exhausted 48 GB on real long paths.
    This implementation needs O(K*N + 128*K*DOF), without pruning candidates.
    """
    import torch
    from cppflow.search import joint_limit_almost_violations_3d,K_JLIM_COST,K_COLLISION_COST
    q=candidates;k,n,dof=q.shape
    external=(K_JLIM_COST*joint_limit_almost_violations_3d(robot,q)
              +K_COLLISION_COST*(self_collision+env_collision)).to(q.device)
    costs=external[:,0].clone()
    memo=torch.zeros((k,n),dtype=torch.int64,device=q.device)
    scale=torch.ones(dof,device=q.device,dtype=q.dtype)
    scale[robot.prismatic_joint_idxs]=5.
    for t in range(1,n):
        next_cost=torch.empty_like(costs)
        for start in range(0,k,128):
            stop=min(start+128,k)
            delta=(q[start:stop,t,None,:]-q[None,:,t-1,:]).abs()*scale
            transitions=torch.maximum(delta.amax(2),costs[None,:])
            transitions=transitions+external[start:stop,t,None]
            next_cost[start:stop],memo[start:stop,t]=transitions.min(1)
        costs=next_cost
    # Backtracking on CPU avoids one GPU synchronization per timestep.
    index=int(costs.argmin());back=memo.cpu().numpy();indices=[]
    for t in range(n-1,-1,-1):
        indices.append(index);index=int(back[index,t])
    return q[torch.tensor(indices[::-1],device=q.device),torch.arange(n,device=q.device)]


def make_sampler(solver,k,budget):
    from cppflow.planners import Planner
    from cppflow.data_types import PlannerSettings
    # Inject trained ABB network, never invoke upstream's mocked random network.
    sampler=object.__new__(Planner)
    sampler._ikflow_solver=solver;sampler._network_width=solver.network_width
    sampler._ikflow_model_name='abb-trained-official-ikflow'
    sampler._cfg=PlannerSettings(k=k,tmax_sec=budget,anytime_mode_enabled=True,verbosity=0)
    return sampler
