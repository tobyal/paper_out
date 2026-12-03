"""Independent Klampt checks of the same six saved paths; direct pair calls."""
import argparse,itertools,time,json
import numpy as np
from klampt import WorldModel,Geometry3D,TriangleMesh
from paper_collision_common import *

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=PRIVATE/'klampt');a=p.parse_args();out=a.output;out.mkdir(parents=True,exist_ok=True)
    if (out/'audit.json').exists():raise FileExistsError(out)
    paths,frames=selection();world=WorldModel();kl=world.loadRobot(str(ROOT/'assets/assumption_robot/robot.urdf'));assert kl.index>=0
    serial=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');active=[child for _,typ,_,_,child in serial.joints if typ!='fixed']
    indices=[kl.link(n).index for n in active];geoms={n:kl.link(n).geometry() for n in NAMES};cars={};sources={};started=time.perf_counter()
    for c in VEHICLE:
        v,f,source=car_arrays(c);mesh=TriangleMesh();mesh.setVertices(v);mesh.setIndices(f);g=Geometry3D();g.setTriangleMesh(mesh);cars[c]=g;sources[c]=source
        print('LOADED',c,flush=True)
    pairs=list(itertools.product(NAMES,VEHICLE));records=[];max_transform_error=0.;selected=[]
    margins={n:float(g.getCollisionMargin()) for n,g in geoms.items()};assert all(v==0 for v in margins.values())
    for item in paths:
        q=item['data']['q'];B_C=np.linalg.inv(item['data']['T_C_B0'])
        for g in cars.values():g.setCurrentTransform(B_C[:3,:3].T.reshape(-1).tolist(),B_C[:3,3].tolist())
        distances=np.zeros((len(q),len(pairs)));hits=np.zeros_like(distances,bool);selected_indices={f['sample_index']:f['key'] for f in item['frames']};began=time.perf_counter()
        for i,row in enumerate(q):
            cfg=np.zeros(len(kl.getConfig()));cfg[indices]=row;kl.setConfig(cfg.tolist());expected=serial.transforms(row)[0]
            for name in NAMES:
                R,t=kl.link(name).getTransform();T=np.eye(4);T[:3,:3]=np.array(R).reshape(3,3).T;T[:3,3]=t
                max_transform_error=max(max_transform_error,float(np.abs(T-expected[name]).max()))
            details=[]
            for k,(name,c) in enumerate(pairs):
                x,y=geoms[name],cars[c];hits[i,k]=x.collides(y);d=x.distance(y);distances[i,k]=d.d
                if i in selected_indices:details.append(dict(link=name,car=c,intersection=bool(hits[i,k]),surface_distance_mm=float(d.d*1000),cp1=list(d.cp1),cp2=list(d.cp2)))
            if i in selected_indices:selected.append(dict(key=selected_indices[i],sample_index=i,pairs=details))
            if i%100==0:print('PROGRESS',item['key'],i,len(q),time.perf_counter()-began,flush=True)
        record=dict(key=item['key'],source_npz_sha256=sha(item['path']),samples=len(q),colliding_states=int(hits.any(1).sum()),min_surface_distance_mm=float(distances.min()*1000),seconds=time.perf_counter()-began)
        np.savez_compressed(out/(item['key']+'.npz'),surface_distance_m=distances,intersections=hits);records.append(record);write(out/'partial.json',dict(paths=records,selected=selected));print('RESULT',record,flush=True)
    assert max_transform_error<1e-10
    write(out/'audit.json',dict(status='COMPLETED',script_sha256=sha(__file__),common_script_sha256=sha(ROOT/'scripts/paper_collision_common.py'),paths=records,selected=selected,environment_pairs=pairs,
        klampt_serial_link_transform_max_difference=max_transform_error,robot_collision_margins=margins,vehicle_sources=sources,seconds=time.perf_counter()-started))

if __name__=='__main__':main()
