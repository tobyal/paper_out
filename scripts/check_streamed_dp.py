"""Regression against the pinned full-tensor recurrence, including penalties."""
import json,time
from types import SimpleNamespace
import torch
from industrial_cppflow.upstream_adapter import industrial_semantics,physical_dp
from cppflow.search import dp_search
from jrl.config import DEVICE

robot=SimpleNamespace(ndof=7,prismatic_joint_idxs=[0],revolute_joint_idxs=list(range(1,7)),
    has_prismatic_joints=True,actuated_joints_limits=[(-1.,2.)]+[(-3.,3.)]*6)
rows=[]
for seed,k,n in [(0,17,13),(1,129,21),(2,175,40),(3,8,1)]:
    torch.manual_seed(seed)
    q=torch.rand((k,n,7),device=DEVICE)*5-2.5
    q[:,:,0]=(q[:,:,0]+2.5)*.6-1
    sc=(torch.rand((k,n),device=DEVICE)<.1).float();ec=(torch.rand((k,n),device=DEVICE)<.1).float()
    with industrial_semantics('kinematics_debug'):
        expected=dp_search(robot,q,sc,ec,use_cuda=True,verbosity=0)
        actual=physical_dp(robot,q,sc,ec)
    assert torch.equal(actual,expected),(seed,(actual-expected).abs().max().item())
    rows.append(dict(seed=seed,k=k,n=n,bitwise_equal=True))
print(json.dumps({'status':'PASSED','cases':rows}))
