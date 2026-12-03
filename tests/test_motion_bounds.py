"""Regression checks for articulated interval reach bounds, independent of CAD."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from v42_common import MotionBounds,NAMES
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.clearance_scene import ClearanceScene

def test_link_and_relative_self_motion_bounds(tmp_path):
    rng=np.random.default_rng(421);xml=['<robot name="synthetic"><link name="rail_base"/>']
    for i,n in enumerate(NAMES):
        parent='rail_base' if i==0 else NAMES[i-1];typ='prismatic' if i==0 else 'revolute'
        axis='1 0 0' if i%2==0 else '0 0 1'
        xml.append(f'<link name="{n}"/><joint name="j{i}" type="{typ}"><parent link="{parent}"/><child link="{n}"/><origin xyz="0.1 0.2 0.3" rpy="0.1 0.2 0.3"/><axis xyz="{axis}"/><limit lower="-3" upper="3"/></joint>')
    xml.append('</robot>');p=tmp_path/'robot.urdf';p.write_text(''.join(xml));robot=SerialRobot(p)
    meshes={n:dict(vertices=rng.normal(size=(16,3))*.2,origin=np.eye(4)) for n in NAMES}
    pairs=[(NAMES[i],NAMES[j]) for i in range(7) for j in range(i+2,7)];bounds=MotionBounds(robot,meshes,pairs)
    for _ in range(50):
        a=rng.uniform(-2,2,7);b=rng.uniform(-2,2,7);A=robot.transforms(a)[0];B=robot.transforms(b)[0]
        for i,n in enumerate(NAMES):
            v=meshes[n]['vertices'];va=v@A[n][:3,:3].T+A[n][:3,3];vb=v@B[n][:3,:3].T+B[n][:3,3]
            assert np.linalg.norm(va-vb,axis=1).max()<=bounds.link[i]@np.abs(a-b)+1e-12
        for k,(x,y) in enumerate(pairs):
            RA=np.linalg.inv(A[x])@A[y];RB=np.linalg.inv(B[x])@B[y];v=meshes[y]['vertices']
            va=v@RA[:3,:3].T+RA[:3,3];vb=v@RB[:3,:3].T+RB[:3,3]
            assert np.linalg.norm(va-vb,axis=1).max()<=bounds.self_pairs[k]@np.abs(a-b)+1e-12

class AnalyticSlide(ClearanceScene):
    def __init__(self):
        self.margin=.02;self.pairs=[('self','far')]*15
        self.coefficients=np.zeros((57,7));self.coefficients[:42,0]=1.
    def within_distances(self,q,tolerances):
        # Two axis-aligned boxes: surface clearance along x when y=0.
        dx=max(0.,abs(q[0])-.1);dy=max(0.,abs(q[1])-.55)
        return np.r_[np.full(42,np.hypot(dx,dy)),np.ones(15)]<=tolerances

def test_fast_interval_rejects_tunneling_and_budget():
    scene=AnalyticSlide();q=np.zeros((2,7));q[:,0]=[-1.,1.]
    assert not scene.verify_path(q)['passed']
    q[:,1]=2.
    assert scene.verify_path(q)['passed']
    assert not scene.verify_path(q,deadline=0.)['passed']
    q=np.zeros((1,7));q[0,0]=.115
    assert not scene.verify_path(q)['passed']
