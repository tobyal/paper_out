"""Recheck six saved paper paths: source surfaces, distances, and visual LOD.

Uses independent SerialRobot FK and direct FCL pair queries, without broadphase
filtering or robot/world wrappers. No planning, geometry edits, or training.
"""
import argparse,itertools,time,hashlib,json
import numpy as np
import fcl,trimesh
from paper_collision_common import *

def bvh(v,f):
    m=fcl.BVHModel();m.beginModel(len(f),len(v));m.addSubModel(np.asarray(v,float),np.asarray(f,np.int32));m.endModel();return m

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=PRIVATE/'fcl');a=p.parse_args();out=a.output;out.mkdir(parents=True,exist_ok=True)
    if (out/'audit.json').exists():raise FileExistsError(out)
    start=time.perf_counter();paths,frames=selection();meshes,adjacent=robot_meshes();robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    objs={n:fcl.CollisionObject(bvh(d['vertices'],d['faces'])) for n,d in meshes.items()}
    cars={};lod={};sources={}
    for c in VEHICLE:
        v,f,source=car_arrays(c);cars[c]=fcl.CollisionObject(bvh(v,f));sources[c]=source|dict(vertices=len(v),triangles=len(f));del v,f
        v,f,source=lod_arrays(c);lod[c]=fcl.CollisionObject(bvh(v,f));sources[c]['visual_lod']=source|dict(vertices=len(v),triangles=len(f));del v,f
        print('LOADED',c,time.perf_counter()-start,flush=True)
    creq=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
    dreq=fcl.DistanceRequest(enable_nearest_points=True,enable_signed_distance=False)
    def query(x,y):
        collision=bool(fcl.collide(x,y,creq,fcl.CollisionResult()))
        if collision:return True,0.,None
        result=fcl.DistanceResult();distance=float(fcl.distance(x,y,dreq,result));assert distance>=-1e-12
        return False,max(0.,distance),[np.asarray(p).tolist() for p in result.nearest_points]
    # Engine semantics controls are separate from industrial observations.
    outer=trimesh.creation.box(extents=[2,2,2]);inner=trimesh.creation.box(extents=[.2,.2,.2])
    control_outer=fcl.CollisionObject(bvh(outer.vertices,outer.faces));control_inner=fcl.CollisionObject(bvh(inner.vertices,inner.faces))
    controls={}
    for name,t in [('contained',[0,0,0]),('intersecting',[1,0,0]),('separated',[2,0,0])]:
        control_inner.setTransform(fcl.Transform(np.eye(3),np.asarray(t,float)));c,d,_=query(control_outer,control_inner);controls[name]=dict(surface_intersection=c,surface_distance_m=d)
    assert not controls['contained']['surface_intersection'] and abs(controls['contained']['surface_distance_m']-.9)<1e-8
    assert controls['intersecting']['surface_intersection'] and not controls['separated']['surface_intersection']
    self_pairs=[(x,y) for x,y in itertools.combinations(NAMES,2) if tuple(sorted((x,y))) not in adjacent]
    env_pairs=list(itertools.product(NAMES,VEHICLE));summary=[];selected=[]
    for item in paths:
        q=item['data']['q'];base=item['data']['T_C_B0'];B_C=np.linalg.inv(base)
        for obj in list(cars.values())+list(lod.values()):obj.setTransform(fcl.Transform(B_C[:3,:3],B_C[:3,3]))
        dists=np.zeros((len(q),len(env_pairs)));hits=np.zeros_like(dists,dtype=bool);lod_hits=np.zeros_like(hits);lod_dists=np.zeros_like(dists);self_hits=np.zeros((len(q),len(self_pairs)),bool)
        selected_indices={f['sample_index']:f for f in item['frames']};began=time.perf_counter();nearest_per_sample=[]
        for i,row in enumerate(q):
            transforms=robot.transforms(row)[0]
            for name,obj in objs.items():
                T=transforms[name]@meshes[name]['origin'];obj.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
            details=[]
            for k,(name,c) in enumerate(env_pairs):
                hit,dist,points=query(objs[name],cars[c]);hits[i,k]=hit;dists[i,k]=dist
                lh,ld,lp=query(objs[name],lod[c]);lod_hits[i,k]=lh;lod_dists[i,k]=ld
                details.append(dict(link=name,car=c,source_surface_intersection=hit,source_surface_distance_mm=dist*1000,nearest_points_B0=points,
                    visual_surface_intersection=lh,visual_surface_distance_mm=ld*1000,visual_nearest_points_B0=lp))
            for k,(x,y) in enumerate(self_pairs):self_hits[i,k]=bool(fcl.collide(objs[x],objs[y],creq,fcl.CollisionResult()))
            nearest=details[int(np.argmin(dists[i]))];nearest_per_sample.append(dict(index=i,**nearest))
            if i in selected_indices:selected.append(dict(key=selected_indices[i]['key'],source_npz=item['path'].relative_to(ROOT).as_posix(),source_npz_sha256=sha(item['path']),sample_index=i,q_sha256=hashlib.sha256(row.tobytes()).hexdigest(),environment_pairs=details,self_pairs=[self_pairs[k] for k in np.flatnonzero(self_hits[i])]))
            if i%100==0:print('PROGRESS',item['key'],i,len(q),'seconds',time.perf_counter()-began,flush=True)
        min_i,min_pair=np.unravel_index(np.argmin(dists),dists.shape);discrepancies=np.argwhere(hits!=lod_hits)
        result=dict(key=item['key'],source_npz=item['path'].relative_to(ROOT).as_posix(),source_npz_sha256=sha(item['path']),samples=len(q),
            source_colliding_states=int(hits.any(1).sum()),source_self_colliding_states=int(self_hits.any(1).sum()),visual_colliding_states=int(lod_hits.any(1).sum()),
            source_min_surface_distance_mm=float(dists.min()*1000),minimum_node=int(min_i),minimum_pair=list(env_pairs[min_pair]),
            visual_min_surface_distance_mm=float(lod_dists.min()*1000),source_visual_disagreement_pairs=int(len(discrepancies)),
            per_link={name:dict(source_min_surface_distance_mm=float(dists[:,k*3:(k+1)*3].min()*1000),source_colliding_states=int(hits[:,k*3:(k+1)*3].any(1).sum()),visual_colliding_states=int(lod_hits[:,k*3:(k+1)*3].any(1).sum())) for k,name in enumerate(NAMES)},seconds=time.perf_counter()-began)
        np.savez_compressed(out/(item['key']+'.npz'),source_surface_distance_m=dists,source_intersections=hits,visual_surface_distance_m=lod_dists,visual_intersections=lod_hits,self_intersections=self_hits)
        write(out/(item['key']+'_nearest.json'),nearest_per_sample);summary.append(result);print('RESULT',json.dumps(result),flush=True)
        write(out/'partial.json',dict(summary=summary,selected=selected))
    report=dict(status='COMPLETED',scope='Exact saved discrete nodes; triangle-surface intersection and unsigned surface separation, not solid/continuous clearance',
        script_sha256=sha(__file__),common_script_sha256=sha(ROOT/'scripts/paper_collision_common.py'),urdf_sha256=sha(ROOT/'assets/assumption_robot/robot.urdf'),
        robot_sources={n:dict(source=d['source'].relative_to(ROOT).as_posix(),sha256=d['source_sha256']) for n,d in meshes.items()},vehicle_sources=sources,
        controls=controls,environment_pairs=env_pairs,nonadjacent_self_pairs=self_pairs,paths=summary,selected=selected,seconds=time.perf_counter()-start)
    write(out/'audit.json',report);print('COMPLETE',time.perf_counter()-start,flush=True)

if __name__=='__main__':main()
