import numpy as np
import pytest
from industrial_cppflow.geometry import discretize,angular_distance,slerp,pose_matrix,matrix_pose,flange_targets


def test_sampling_exact_boundary_and_sign():
    poses=np.array([[0,0,0,1,0,0,0],[.01,0,0,-1,0,0,0]])
    dense,mapping,original=discretize(poses)
    assert len(dense)==3
    np.testing.assert_array_equal(original,[0,2])
    np.testing.assert_allclose(dense[1],[.005,0,0,1,0,0,0])
    assert angular_distance(dense[-1,3:],poses[-1,3:])<1e-12


def test_zero_translation_with_rotation_and_duplicate_pose():
    q=[np.cos(np.deg2rad(10)),0,0,np.sin(np.deg2rad(10))]
    p=np.array([[0,0,0,1,0,0,0],[0,0,0,*q],[0,0,0,*q]])
    dense,mapping,original=discretize(p)
    assert len(dense)==12
    assert original.tolist()==[0,10,11]
    assert np.max(angular_distance(dense[:-1,3:],dense[1:,3:])) <= np.deg2rad(2)+1e-12


@pytest.mark.parametrize('q',[[0,0,0,0],[float('nan'),0,0,1]])
def test_reject_invalid_quaternion(q):
    with pytest.raises(ValueError):
        slerp(q,[1,0,0,0],.5)


def test_tcp_interpolation_precedes_flange_conversion():
    p=np.array([[0,0,0,1,0,0,0],[0,0,0,0,0,0,1]])
    tcp,_,_=discretize(p,rotation_step_rad=np.pi/2)
    tool=np.eye(4);tool[0,3]=.6
    flange=flange_targets(tcp,np.eye(4),np.eye(4),tool)
    np.testing.assert_allclose(flange[1,:3],[0,-.6,0],atol=1e-12)
    assert not np.allclose(flange[1,:3],.5*(flange[0,:3]+flange[-1,:3]))
    for t,f in zip(tcp,flange):
        np.testing.assert_allclose(pose_matrix(f)@tool,pose_matrix(t),atol=1e-12)
    with pytest.raises(ValueError,match='calibration_missing'):
        flange_targets(tcp,np.eye(4),None,tool)


def test_invalid_reflection():
    T=np.eye(4);T[0,0]=-1
    with pytest.raises(ValueError):matrix_pose(T)
