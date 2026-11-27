"""Industrial normalized-bottleneck DP; explicitly differs from upstream units.

Recurrence V[n,j] = max(node_penalty[n,j], min_i max(V[n-1,i], edge(i,j))).
Finite multi-turn revolute joints and prismatic joints NEVER wrap.
"""
import numpy as np


def normalized_bottleneck_dp(candidates, penalties=None, prismatic_indices=(0,),
                             prismatic_step_m=.02,revolute_step_rad=np.deg2rad(7)):
    q=np.asarray(candidates,float)  # [K,N,D]
    if q.ndim!=3 or min(q.shape)==0 or not np.isfinite(q).all():raise ValueError('invalid candidates')
    k,n,d=q.shape
    p=np.zeros((k,n)) if penalties is None else np.asarray(penalties,float)
    if p.shape!=(k,n) or np.isnan(p).any() or (p<0).any():raise ValueError('invalid penalties')
    scales=np.full(d,revolute_step_rad);scales[list(prismatic_indices)]=prismatic_step_m
    if (scales<=0).any():raise ValueError('nonpositive step')
    value=p[:,0].copy();back=np.zeros((n,k),dtype=int)
    for t in range(1,n):
        edge=(np.abs(q[:,t-1,None,:]-q[None,:,t,:])/scales).max(axis=-1)
        costs=np.maximum(value[:,None],edge)
        back[t]=costs.argmin(axis=0)
        value=np.maximum(costs.min(axis=0),p[:,t])
    indices=np.zeros(n,dtype=int);indices[-1]=value.argmin()
    for t in range(n-1,0,-1):indices[t-1]=back[t,indices[t]]
    return q[indices,np.arange(n)],indices,float(value[indices[-1]])
