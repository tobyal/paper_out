"""Exercise real upstream differencing LM on short and ordinary paths."""
import numpy as np
import torch
import cppflow.optimization as opt
from cppflow.data_types import Problem,Constraints
from jrl.config import DEVICE
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.upstream_adapter import industrial_semantics
from industrial_cppflow.io import write_json

robot=jrl_robot('assets/assumption_robot/robot.urdf');original=opt.levenberg_marquardt_full;rows=[]
for n in [2,3,7,8,12]:
    q=torch.tensor([1.2,.2,-.3,.6,.7,.5,-.9],device=DEVICE,dtype=torch.float32).repeat(n,1)
    q[:,1]+=torch.linspace(0,1.5,n,device=DEVICE);target=robot.forward_kinematics(q)
    problem=Problem(Constraints(.01,.1,7.,2.),target,None,robot,'short_fixture','synthetic_debug',[],[],[],[])
    observed=[]
    def record(problem,state,params,*args,**kwargs):
        observed.append(dict(configurations=len(state.x),anchors=params.n_virtual_configs,enabled=params.use_virtual_configs))
        return original(problem,state,params,*args,**kwargs)
    opt.levenberg_marquardt_full=record
    try:
        with industrial_semantics('kinematics_debug',lm_damping=.001,stable_pose=True):
            result=opt.run_lm_optimization(problem,q,max_n_steps=4,tmax_sec=10,return_if_valid_after_n_steps=0,convergence_threshold=.005,verbosity=0)
        assert opt.levenberg_marquardt_full is record
        assert observed and all(r['anchors']==min(4,(n-1)//2) for r in observed)
        assert torch.isfinite(result.x_opt).all()
        rows.append(dict(n=n,observed=observed,finite=True))
    finally:opt.levenberg_marquardt_full=original
assert opt.ALT_LOSS_V2_1_DIFF.n_virtual_configs==4
write_json('results/v3/short_path_anchor_check.json',dict(status='PASSED',cases=rows,
    scope='Actual official differencing LM; cap endpoint anchor count only where upstream domain assertion fails; global settings restored'))
print('SHORT_PATH_ANCHORS_PASSED',rows)
