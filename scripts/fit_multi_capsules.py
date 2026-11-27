"""Cluster source triangles, enclosing every complete triangle in a local capsule."""
import argparse
from pathlib import Path
import numpy as np
import trimesh
from scipy.cluster.vq import kmeans2
from scipy.spatial import cKDTree
from industrial_cppflow.io import read_json,write_json,sha256

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    p.add_argument('--clusters',type=int,default=12);a=p.parse_args();cfg=read_json(a.config);root=Path(a.config).resolve().parents[2]
    entries=[];records=[]
    for joint in cfg['joints']:
        if not joint.get('mesh'):continue
        src=root/joint['mesh'];mesh=trimesh.load(src,process=False);centers=mesh.triangles_center
        sample=centers[np.linspace(0,len(centers)-1,min(len(centers),10000),dtype=int)]
        means,_=kmeans2(sample,a.clusters,iter=40,minit='++',seed=20261127)
        labels=cKDTree(means).query(centers)[1]
        for k in range(a.clusters):
            faces=mesh.faces[labels==k]
            if not len(faces):continue
            v=mesh.vertices[np.unique(faces.ravel())];center=v.mean(0)
            _,axes=np.linalg.eigh(np.cov((v-center).T));axis=axes[:,-1];u=(v-center)@axis
            radius=np.linalg.norm(v-center-np.outer(u,axis),axis=1).max()+1e-6
            cap=np.r_[center+u.min()*axis,center+u.max()*axis,radius]
            entries.append({'link':joint['child'],'cluster':k,'capsule':cap.tolist(),'triangles':len(faces),
                'mesh_sha256':sha256(src),'covers':'every vertex of every assigned triangle; capsule convexity encloses full triangles'})
        records.append({'link':joint['child'],'triangles':len(mesh.faces),'clusters':a.clusters})
    write_json(a.output,{'format':'multi_capsule_v1','status':'ASSUMPTION','entries':entries,'records':records,
        'formal_eligible':False,'source_sha256':sha256(__file__),'ignored_pairs':'same link + immediate parent-child only',
        'coverage':'seven main-chain meshes, no tool/physical carriage/auxiliary balance mechanism'})

if __name__=='__main__':main()
