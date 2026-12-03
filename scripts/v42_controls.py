"""Small independent collision regressions: containment and between-node motion."""
import numpy as np
import fcl,trimesh
from v42_audit import audit,bvh
from v42_common import OUT,write

class SlidingBoxes:
    def __init__(self):
        obstacle=trimesh.creation.box(extents=[.1,1,1]);moving=trimesh.creation.box(extents=[.1,.1,.1])
        self.a=fcl.CollisionObject(bvh(obstacle.vertices,obstacle.faces));self.b=fcl.CollisionObject(bvh(moving.vertices,moving.faces))
        self.pairs=[('moving_box','fixed_box')]*42+[('self_control','far')]*15;self.bounds=self
    def base(self,T):pass
    def pair_displacement(self,dq):return np.r_[np.full(42,abs(dq[0])),np.zeros(15)]
    def query(self,q):
        self.b.setTransform(fcl.Transform(np.eye(3),np.array([q[0],q[1],0.])))
        hit=bool(fcl.collide(self.a,self.b,fcl.CollisionRequest(),fcl.CollisionResult()))
        d=0. if hit else fcl.distance(self.a,self.b,fcl.DistanceRequest(),fcl.DistanceResult())
        return np.r_[np.full(42,d),np.ones(15)],np.r_[np.full(42,hit),np.zeros(15,dtype=bool)]

scene=SlidingBoxes();q=np.zeros((2,7));q[:,0]=[-1,1]
cross=audit(scene,dict(q=q,T_C_B0=np.eye(4)),OUT/'controls/crossing',dict(key='thin_obstacle_crossing'))
assert cross['results']['source']['node_intersections']==0
assert cross['results']['source']['intermediate_intersections']>0
assert not cross['results']['source']['margins']['0']
q[:,1]=2.
free=audit(scene,dict(q=q,T_C_B0=np.eye(4)),OUT/'controls/separated',dict(key='separated_motion'))
assert free['results']['source']['margins']['20']
write(OUT/'controls/summary.json',dict(status='PASSED',crossing_detected_between_clear_endpoints=True,separated_interval_20mm=True,
    containment_control='Existing paper_collision_audit_private/containment_b closed-box five-ray controls reused'))
print('CONTROLS PASSED',flush=True)
