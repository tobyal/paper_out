"""Bidirectional component containment at every audited configuration.

Uses the existing exact-weld topology only as an analysis index. Convex hulls
accelerate exact transformed component AABBs; they are never collision solids.
Open/ambiguous candidates are flagged, not filled or silently certified.
"""
import argparse,time,json,itertools
import numpy as np
from scipy.spatial import ConvexHull,QhullError
from v42_common import *
from paper_collision_containment import Query
from paper_collision_common import PRIVATE

def hull_vertices(v):
    try:return v[ConvexHull(v).vertices]
    except QhullError:return v

def component_test(inner,outer,lo,hi,seed,key,direction,records):
    cb=outer.regions
    for ri in range(len(lo)):
        possible=np.flatnonzero(np.all(cb['bbox_min']<=lo[ri]+1e-9,axis=1)&np.all(cb['bbox_max']>=hi[ri]-1e-9,axis=1))
        for ci in possible:
            result=outer.inside(seed[ri],int(ci))
            records.append(dict(**key,direction=direction,inner_region=ri,outer_region=int(ci),**result))

def main():
    p=argparse.ArgumentParser();p.add_argument('--audit',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    if (a.output/'audit.json').exists():raise FileExistsError(a.output)
    report=json.loads((a.audit/'audit.json').read_text());meshes,adjacent=robot_meshes();robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    queries={n:Query(d['vertices'],d['faces'],PRIVATE/'topology'/(n+'_regions.npz'),True) for n,d in meshes.items()}
    for q in queries.values():q.component_vertices=[hull_vertices(v) for v in q.component_vertices]
    started=time.perf_counter();records=[];per_path={};states={}
    for r in report['paths']:
        key=r['identity']['key'];d=load(a.audit/key/'queries.npz');source=load(ROOT/r['identity']['path'])
        assert sha(a.audit/key/'queries.npz')==r['query_sha256'];states[key]=(d,source['T_C_B0'])
        per_path[key]=dict(configurations=len(d['q']),query_sha256=r['query_sha256'],source_sha256=r['identity']['sha256'])
    for component_index,c in enumerate(VEHICLE):
        v,f,_=car_arrays(c);car=Query(v,f,PRIVATE/'topology'/(c+'_regions.npz'));del v,f
        cb=car.regions;print('LOADED',c,time.perf_counter()-started,flush=True)
        for key,(d,base) in states.items():
            for sample,q in enumerate(d['q']):
                transforms=robot.transforms(q)[0]
                for ni,name in enumerate(NAMES):
                    if d['intersection'][sample,ni*3+component_index]:continue
                    rq=queries[name];rb=rq.regions;T=base@transforms[name]@meshes[name]['origin'];inv=np.linalg.inv(T)
                    verts=[v@T[:3,:3].T+T[:3,3] for v in rq.component_vertices]
                    lo=np.array([v.min(0) for v in verts]);hi=np.array([v.max(0) for v in verts]);seeds=rb['seeds']@T[:3,:3].T+T[:3,3]
                    common=dict(key=key,sample=sample,link=name,car=c)
                    component_test(rq,car,lo,hi,seeds,common,'robot_in_car',records)
                    # Reverse inclusion: world AABB is a necessary filter, then
                    # test actual car representative points in local robot space.
                    for ri in range(len(lo)):
                        possible=np.flatnonzero(np.all(cb['bbox_min']>=lo[ri]-1e-9,axis=1)&np.all(cb['bbox_max']<=hi[ri]+1e-9,axis=1))
                        for ci in possible:
                            point=cb['seeds'][ci]@inv[:3,:3].T+inv[:3,3];res=rq.inside(point,ri)
                            records.append(dict(**common,direction='car_in_robot',inner_region=int(ci),outer_region=ri,**res))
            write(a.output/('partial_'+c+'.json'),records);print('TESTED',c,key,len(records),time.perf_counter()-started,flush=True)
        del car
    # Both directions for nonadjacent robot components, using the same queries.
    self_pairs=[(x,y) for x,y in itertools.combinations(NAMES,2) if tuple(sorted((x,y))) not in adjacent]
    for key,(d,base) in states.items():
        for sample,q in enumerate(d['q']):
            transforms=robot.transforms(q)[0]
            for k,(x,y) in enumerate(self_pairs):
                if d['intersection'][sample,42+k]:continue
                for inner,outer in [(x,y),(y,x)]:
                    iq=queries[inner];oq=queries[outer]
                    T=np.linalg.inv(transforms[outer]@meshes[outer]['origin'])@transforms[inner]@meshes[inner]['origin']
                    verts=[v@T[:3,:3].T+T[:3,3] for v in iq.component_vertices]
                    lo=np.array([v.min(0) for v in verts]);hi=np.array([v.max(0) for v in verts]);seeds=iq.regions['seeds']@T[:3,:3].T+T[:3,3]
                    component_test(iq,oq,lo,hi,seeds,dict(key=key,sample=sample,link=inner,car=outer),'self',records)
        print('SELF',key,len(records),flush=True)
    for key in per_path:
        subset=[r for r in records if r['key']==key]
        per_path[key].update(candidate_pairs=len(subset),closed_inside=sum(r['closed_component'] and r['inside_all_rays'] for r in subset),
            open_inside=sum(not r['closed_component'] and r['inside_all_rays'] for r in subset),ambiguous=sum(r['ambiguous'] for r in subset))
    write(a.output/'audit.json',dict(status='COMPLETED',script_sha256=sha(__file__),
        query_implementation_sha256=sha(ROOT/'scripts/paper_collision_containment.py'),
        topology_hashes={n:sha(PRIVATE/'topology'/(n+'_regions.npz')) for n in list(NAMES)+list(VEHICLE)},
        paths=per_path,records=records,seconds=time.perf_counter()-started,
        limitation='Component parity evidence, not certification of open/nonmanifold CAD solid semantics; hulls used solely for exact transformed AABB extrema'))

if __name__=='__main__':main()
