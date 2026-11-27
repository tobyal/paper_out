import itertools
import numpy as np
from industrial_cppflow.evaluation import evaluate_path
from industrial_cppflow.search import normalized_bottleneck_dp


def test_metrics_physical_multi_turn_and_rail():
    q=np.array([[1.,np.deg2rad(359)],[1.01,np.deg2rad(-359)]])
    poses=np.array([[0,0,0,1,0,0,0],[0,0,0,-1,0,0,0]])
    r=evaluate_path(q,poses,poses,[[0,4],[-7,7]],self_collisions=[False,False])
    assert np.isclose(r['mjac_prismatic_mm'],10)
    assert np.isclose(r['mjac_revolute_deg'],718)
    assert not r['success']
    assert r['rot_err_deg']['max']==0
    r=evaluate_path(q,poses,poses,[[0,4],[-7,7]])
    assert r['status']=='BLOCKED'


def test_units_and_missing_env():
    q=np.zeros((2,2));poses=np.array([[0,0,0,1,0,0,0]]*2,dtype=float)
    actual=poses.copy();actual[:,0]=.00005
    r=evaluate_path(q,poses,actual,[[-1,1]]*2,self_collisions=[False,False],scene='vehicle_env')
    assert r['pos_err_mm']['max']==.05 and not r['success']


def test_synthetic_or_upstream_success_is_not_industrial_acceptance():
    q=np.zeros((2,2));poses=np.array([[0,0,0,1,0,0,0]]*2,dtype=float)
    r=evaluate_path(q,poses,poses,[[-1,1]]*2,self_collisions=[False,False],env_collisions=[False,False],scene='vehicle_env')
    assert r['success'] and not r['industrial_success']


def test_dp_exhaustive_oracle():
    rng=np.random.default_rng(4);q=rng.normal(size=(3,4,2))*.03
    penalties=np.zeros((3,4));penalties[0,1]=100
    path,indices,cost=normalized_bottleneck_dp(q,penalties)
    def score(ix):
        x=q[ix,np.arange(4)]
        return max(penalties[ix,np.arange(4)].max(),(abs(np.diff(x,axis=0))/[.02,np.deg2rad(7)]).max())
    oracle=min(score(list(ix)) for ix in itertools.product(range(3),repeat=4))
    assert np.isclose(cost,oracle) and np.isclose(score(indices),oracle)


def test_rail_never_angle_wrap():
    q=np.array([[[0,0],[2*np.pi,0]]],float)
    _,_,cost=normalized_bottleneck_dp(q)
    assert np.isclose(cost,2*np.pi/.02)
