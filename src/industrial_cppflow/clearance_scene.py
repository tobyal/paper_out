"""V4.2 source/display clearance and articulated edge acceptance.

Adds a declared nominal environment margin without changing input geometry.
Containment is validated separately with component parity; no closed-CAD claim.
"""
import time
from pathlib import Path
import numpy as np
from .mesh_scene import MeshScene
from .io import read_json,sha256

class ClearanceScene(MeshScene):
    def __init__(self,robot,base,margin_m=.020,prepared='results/v42/geometry'):
        from klampt import Geometry3D,TriangleMesh
        super().__init__(robot,base);self.margin=margin_m;prepared=Path(prepared);meta=read_json(prepared/'manifest.json')
        assert meta['urdf_sha256']==sha256('assets/assumption_robot/robot.urdf')
        assert [list(x) for x in self.pairs]==meta['self_pairs']
        self.coefficients=np.array(meta['pair_coefficients']);self.lod=[];T=np.linalg.inv(base)
        for c in ['frame','lower','doors']:
            p=prepared/(c+'.npz');assert sha256(p)==meta['lod'][c]['cache_sha256']
            with np.load(p) as d:
                mesh=TriangleMesh();mesh.setVertices(d['vertices']);mesh.setIndices(d['indices'])
            g=Geometry3D();g.setTriangleMesh(mesh);g.setCurrentTransform(T[:3,:3].T.ravel().tolist(),T[:3,3].tolist());self.lod.append(g)
        self.scope+='; V4.2 source AND unchanged visual LOD clearance; linear-q interval acceptance; containment audited separately'
    def state(self,q,details=False):
        if not np.isfinite(q).all():return True,True,{'invalid':True}
        self.robot.set_klampt_robot_config(q);kl=self.robot._klampt_robot;self.query_count+=1
        sc=[];ec=[]
        for x,y in self.pairs:
            if kl.link(x).geometry().collides(kl.link(y).geometry()):
                sc.append([x,y])
                if not details:break
        for kind,geoms in [('source',self.geometries),('lod',self.lod)]:
            for n in self.names:
                for i,g in enumerate(geoms):
                    if kl.link(n).geometry().withinDistance(g,self.margin):
                        ec.append([n,kind,i])
                        if not details:return bool(sc),True,dict(self_pairs=sc,environment_pairs=ec)
        return bool(sc),bool(ec),dict(self_pairs=sc,environment_pairs=ec)
    def distances(self,q):
        self.robot.set_klampt_robot_config(q);kl=self.robot._klampt_robot;self.query_count+=1
        pairs=[(kl.link(n).geometry(),g) for gs in [self.geometries,self.lod] for n in self.names for g in gs]
        pairs += [(kl.link(x).geometry(),kl.link(y).geometry()) for x,y in self.pairs]
        values=np.array([max(0.,x.distance(y).d) for x,y in pairs])
        if not np.isfinite(values).all():raise ValueError('Nonfinite clearance')
        return values
    def verify_path(self,q,deadline=None,max_depth=16):
        start=time.perf_counter();threshold=np.r_[np.full(42,self.margin),np.zeros(len(self.pairs))];cache={};leaves=0;failure=None
        def query(x,tolerance):
            key=np.asarray(x,dtype=np.float64).tobytes()+tolerance.tobytes()
            if key not in cache:
                if deadline is not None and time.perf_counter()>deadline:raise TimeoutError('geometry deadline')
                cache[key]=self.within_distances(x,tolerance)
            return cache[key]
        def segment(a,b,i,depth):
            nonlocal failure,leaves
            m=(a+b)/2;reach=self.coefficients@np.abs(b-a)*.5
            # The full articulated interval lies within reach of its midpoint.
            # A boolean tolerance query proves separation without calculating
            # every far-away exact closest pair on the 23-million-face vehicle.
            if not query(m,threshold+reach+1e-9).any():leaves+=1;return True
            if query(m,threshold+1e-9).any():failure=dict(segment=i,reason='clearance_violation');return False
            if depth>=max_depth:failure=dict(segment=i,reason='unresolved_interval');return False
            return segment(a,m,i,depth+1) and segment(m,b,i,depth+1)
        try:
            valid=all(segment(q[i],q[i+1],i,0) for i in range(len(q)-1))
            if len(q)==1:valid=not query(q[0],threshold+1e-9).any()
        except TimeoutError:valid=False;failure=dict(reason='geometry_deadline')
        return dict(passed=valid,queries=len(cache),seconds=time.perf_counter()-start,failure=failure,
            accepted_intervals=leaves,source_lower_mm=self.margin*1000 if valid else None,
            lod_lower_mm=self.margin*1000 if valid else None,self_lower_mm=0. if valid else None,
            bound_role='Strict threshold proved by tolerance queries plus 1e-9 m guard; not a measured minimum')
    def within_distances(self,q,tolerances):
        self.robot.set_klampt_robot_config(q);kl=self.robot._klampt_robot;self.query_count+=1
        pairs=[(kl.link(n).geometry(),g) for gs in [self.geometries,self.lod] for n in self.names for g in gs]
        pairs += [(kl.link(x).geometry(),kl.link(y).geometry()) for x,y in self.pairs]
        return np.array([x.withinDistance(y,float(t)) for (x,y),t in zip(pairs,tolerances)],bool)
