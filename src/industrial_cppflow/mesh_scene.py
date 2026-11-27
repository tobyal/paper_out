"""Persistent source-triangle collision queries in the declared nominal scene.

No proxy, decimation, or invented installed-tool geometry. Queries are discrete
surface intersection tests, not swept-volume or watertight containment proofs.
"""
from pathlib import Path
import itertools,time
import numpy as np
from .io import sha256


class MeshScene:
    def __init__(self,robot,T_C_B0,data_root='data/raw/涂装工站',cache_root='assets/nominal_vehicle_cache'):
        from klampt import Geometry3D,TriangleMesh
        self.robot=robot;self.geometries=[];self.sources=[];self.query_count=0
        self.names=['robot_base']+[f'link_{i}' for i in range(1,7)]
        adjacent={tuple(sorted((j.parent,j.child))) for j in robot._end_effector_kinematic_chain}
        self.pairs=[(x,y) for x,y in itertools.combinations(self.names,2) if tuple(sorted((x,y))) not in adjacent]
        transform=np.linalg.inv(T_C_B0);started=time.perf_counter()
        for name in ['车架数模下降70.obj','底盘下降70.obj','车门数模下降70.obj']:
            path=Path(data_root)/name;source_hash=sha256(path)
            cache=Path(cache_root)/(source_hash+'_metres.npz');geom=Geometry3D()
            if cache.exists():
                with np.load(cache) as data:
                    mesh=TriangleMesh();mesh.setVertices(data['vertices']);mesh.setIndices(data['indices']);geom.setTriangleMesh(mesh)
            else:
                if not geom.loadFile(str(path.resolve())):raise RuntimeError('Cannot load '+name)
                geom.transform((np.eye(3)*.001).T.reshape(-1).tolist(),[0.,0.,0.])
                mesh=geom.getTriangleMesh();cache.parent.mkdir(parents=True,exist_ok=True)
                temp=cache.with_suffix('.tmp.npz');np.savez(temp,vertices=mesh.getVertices(),indices=mesh.getIndices());temp.replace(cache)
            geom.setCurrentTransform(transform[:3,:3].T.reshape(-1).tolist(),transform[:3,3].tolist())
            self.geometries.append(geom);self.sources.append({'name':name,'sha256':source_hash})
        self.load_seconds=time.perf_counter()-started
        self.scope='original main-chain and vehicle triangles; tool, physical rail, auxiliary linkage omitted'

    def state(self,q,details=False):
        if not np.isfinite(q).all():return True,True,{'invalid':True}
        self.robot.set_klampt_robot_config(q);kl=self.robot._klampt_robot;self.query_count+=1
        self_pairs=[];env_pairs=[]
        for x,y in self.pairs:
            if kl.link(x).geometry().collides(kl.link(y).geometry()):
                self_pairs.append([x,y])
                if not details:break
        for name in self.names:
            for source,geom in zip(self.sources,self.geometries):
                if kl.link(name).geometry().collides(geom):
                    env_pairs.append([name,source['name']])
                    if not details:break
            if env_pairs and not details:break
        return bool(self_pairs),bool(env_pairs),dict(self_pairs=self_pairs,environment_pairs=env_pairs)

    def path(self,q):
        rows=[self.state(row) for row in q]
        return np.array([r[0] for r in rows]),np.array([r[1] for r in rows])
