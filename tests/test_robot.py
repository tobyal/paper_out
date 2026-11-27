from pathlib import Path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from industrial_cppflow.robot import SerialRobot,build_robot,require_verified,CalibrationMissing

ROOT=Path(__file__).resolve().parents[1]

def test_formal_model_rejects_missing_calibration():
    from industrial_cppflow.io import read_json
    with pytest.raises(CalibrationMissing):
        require_verified(read_json(ROOT/'configs/verified/abb.json'),'ECCO_0_50_NEW','isvwobj_pegsus')


def test_jacobian_with_rail_and_tool(tmp_path):
    model=SerialRobot(build_robot(ROOT/'configs/assumption/abb_reconstructed.json',tmp_path,formal=False))
    q=np.array([1.2,.2,-.3,.6,.7,.5,-.9]);tool=np.eye(4);tool[:3,3]=[.1,-.2,.6]
    J=model.jacobian(q,tool);num=np.zeros_like(J);eps=1e-6
    for i in range(7):
        dq=np.zeros(7);dq[i]=eps
        a=model.transforms(q+dq)[0]['flange']@tool;b=model.transforms(q-dq)[0]['flange']@tool
        num[:3,i]=(a[:3,3]-b[:3,3])/(2*eps)
        num[3:,i]=Rotation.from_matrix(a[:3,:3]@b[:3,:3].T).as_rotvec()/(2*eps)
    np.testing.assert_allclose(J,num,atol=1e-8)
    np.testing.assert_allclose(J[:,0],[1,0,0,0,0,0],atol=1e-10)


def test_documented_l10_wrist_center(tmp_path):
    model=SerialRobot(build_robot(ROOT/'configs/assumption/abb_reconstructed.json',tmp_path,formal=False))
    q=np.zeros(7)
    np.testing.assert_allclose(model.fk(q,link='link_5')[0,:3],[1.7,0,1.72],atol=1e-12)
    q[3]=np.deg2rad(-30)
    np.testing.assert_allclose(model.fk(q,link='link_5')[0,[0,2]],[1.424,2.450],atol=.001)
