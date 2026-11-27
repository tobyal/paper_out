"""Conservative PCA capsule around each actual link mesh. Debug proxy, not calibrated."""
import argparse
from pathlib import Path
import numpy as np
import trimesh
from industrial_cppflow.io import write_json,read_json,sha256


def main():
    p=argparse.ArgumentParser();p.add_argument('--config',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();cfg=read_json(a.config);root=Path(a.config).resolve().parents[2];caps={'rail_base':None};records=[]
    for j in cfg['joints']:
        if not j.get('mesh'):caps[j['child']]=None;continue
        file=root/j['mesh'];mesh=trimesh.load(file,process=False);v=np.unique(mesh.vertices,axis=0)
        center=v.mean(0);_,vec=np.linalg.eigh(np.cov((v-center).T));axis=vec[:,-1]
        projection=(v-center)@axis;lo,hi=projection.min(),projection.max()
        # Whole vertex set lies inside this finite capsule; convexity also encloses triangles.
        radius=np.linalg.norm(v-center-np.outer(projection,axis),axis=1).max()+1e-6
        cap=np.r_[center+lo*axis,center+hi*axis,radius]
        caps[j['child']]=cap.tolist()
        records.append({'link':j['child'],'mesh_sha256':sha256(file),'vertices':len(v),'radius_m':radius,
                        'axis_length_m':hi-lo,'mesh_bounds_m':mesh.bounds.tolist()})
    write_json(a.output,{'status':'ASSUMPTION','capsules':caps,'records':records,
        'ignored_pairs':'JRL immediate parent-child only; geometry-free rail_base/flange have no geometry',
        'coverage':'seven main-chain meshes only; missing auxiliary linkage, tool, physical rail carriage',
        'formal_eligible':False,'algorithm':'PCA axis full projection extent + maximum radial distance, enclosing vertices',
        'source_sha256':sha256(__file__)})

if __name__=='__main__':main()
