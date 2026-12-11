"""Checks for baseline adapters that can change how outputs are accepted."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("trimesh", reason="V6.3 geometry environment")
pytest.importorskip("fcl", reason="V6.3 geometry environment")

from v63_assets import capsule
import v63_verify


def test_capsule_encloses_source_vertices():
    vertices=np.array([[0.,0.,0.],[-.4,.1,-.21],[.4,-.08,.3],[-.3,-.18,0.],[.38,.02,.2]])
    p1,p2,r=np.split(np.array(capsule(vertices)),[3,6])
    delta=p2-p1
    projected=p1+np.clip((vertices-p1)@delta/(delta@delta),0,1)[:,None]*delta
    assert np.linalg.norm(vertices-projected,axis=1).max()<=r[0]


def test_validation_sampling_keeps_every_native_configuration(monkeypatch):
    robot=SimpleNamespace(fk=lambda x:x.copy())
    monkeypatch.setattr(v63_verify,"geo",SimpleNamespace(scene=SimpleNamespace(robot=robot)),raising=False)
    target=SimpleNamespace(tcp=np.tile([0.,0.,0.,1.,0.,0.,0.],(3,1)),
                           command=lambda joints,poses:dict(q=joints,poses=poses))
    native=np.zeros((3,7))
    native[1,0]=.015
    native[2,1]=.11
    sampled=v63_verify.sample(target,native)
    np.testing.assert_array_equal(sampled["q"][sampled["node_indices"]],native)
    assert abs(np.diff(sampled["q"][:,0])).max()<=.002
    assert abs(np.diff(sampled["q"][:,1:],axis=0)).max()<=np.deg2rad(.5)
    a=sampled["sample_mapping"][:,1,None]
    j=sampled["sample_mapping"][:,0].astype(int)
    np.testing.assert_array_equal(sampled["q"],(1-a)*native[j]+a*native[j+1])
