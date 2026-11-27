import numpy as np
import pytest
from industrial_cppflow.nominal import external_series
from industrial_cppflow.geometry import flange_targets,pose_matrix

def test_scalar_external_axis_and_malformed_series():
    assert np.array_equal(external_series(1.,3),[1.,1.,1.])
    assert np.array_equal(external_series([1.,2.],2),[1.,2.])
    with pytest.raises(ValueError):external_series([1.,2.],3)
    with pytest.raises(ValueError):external_series(float('nan'),3)

def test_nominal_transforms_recover_original_tcp_in_car_frame():
    base=np.eye(4);base[:3,:3]=np.diag([-1.,-1.,1.]);base[:3,3]=[2.3,-1.6,.65]
    tool=np.eye(4);tool[2,3]=.59
    original=np.array([[.4,.7,.01,.5,.5,.5,.5]])
    flange=flange_targets(original,base,np.eye(4),tool)
    assert np.allclose(base@pose_matrix(flange[0])@tool,pose_matrix(original[0]),atol=1e-12)


def test_invalid_ik_candidates_stay_in_denominator():
    from industrial_cppflow.evaluation import candidate_pose_errors
    class FK:
        def forward_kinematics_klampt(self,q):
            assert np.isfinite(q).all()
            return np.array([[0,0,0,1,0,0,0],[0,0,0,0,0,0,0]],float)[:len(q)]
    q=np.zeros((3,7));q[2,0]=np.nan;ref=np.tile([0,0,0,1,0,0,0],(3,1))
    _,pos,rot,finite=candidate_pose_errors(FK(),q,ref)
    assert finite.tolist()==[True,False,False]
    assert ((pos<=.1)&(rot<=.1)).sum()==1
    assert np.isinf(pos[1:]).all()
