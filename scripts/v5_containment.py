"""Checkpointed V4.2 component inclusion diagnostics for arbitrary saved audits."""
import argparse,itertools,time
import numpy as np
from scipy.spatial import ConvexHull
from v5_common import *
from v42_common import robot_meshes,SerialRobot,NAMES,VEHICLE,car_arrays
from v42_containment import hull_vertices,component_test
from paper_collision_containment import Query
from paper_collision_common import PRIVATE

class ContainmentScene:
    def __init__(self):
        self.meshes,adjacent=robot_meshes();self.robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
        self.pairs=[(x,y) for x,y in itertools.combinations(NAMES,2) if tuple(sorted((x,y))) not in adjacent]
        self.queries={};self.arrays={};self.components={};self.hulls={}
        for n,d in self.meshes.items():
            q=Query(d['vertices'],d['faces'],PRIVATE/'topology'/(n+'_regions.npz'),True)
            q.component_vertices=[hull_vertices(v) for v in q.component_vertices];self.queries[n]=q;self.arrays[n]=(d['vertices'],d['faces'])
        for c in VEHICLE:
            v,f,_=car_arrays(c);self.arrays[c]=(v,f);self.queries[c]=Query(v,f,PRIVATE/'topology'/(c+'_regions.npz'))
            print('CONTAINMENT LOADED',c,flush=True)
    def vertices(self,name,region):
        key=(name,region)
        if key not in self.components:
            v,f=self.arrays[name];top=self.queries[name].regions
            self.components[key]=v[np.unique(f[top['face_regions']==region].ravel())]
        return self.components[key]
    def resolve(self,r,transforms,base):
        if r['direction']=='car_in_robot':
            inner,outer=r['car'],r['link'];T=np.linalg.inv(base@transforms[outer]@self.meshes[outer]['origin'])
        elif r['direction']=='robot_in_car':
            inner,outer=r['link'],r['car'];T=base@transforms[inner]@self.meshes[inner]['origin']
        else:
            inner,outer=r['link'],r['car'];T=np.linalg.inv(transforms[outer]@self.meshes[outer]['origin'])@transforms[inner]@self.meshes[inner]['origin']
        key=(outer,r['outer_region']);points=self.vertices(inner,r['inner_region'])
        try:
            if key not in self.hulls:self.hulls[key]=ConvexHull(self.vertices(*key)).equations
            equations=self.hulls[key];p=points@T[:3,:3].T+T[:3,3]
            # Chunk vertices to avoid allocating very large component x plane arrays.
            separation=np.full(len(equations),np.inf)
            for start in range(0,len(p),1024):separation=np.minimum(separation,(p[start:start+1024]@equations[:,:3].T+equations[:,3]).min(0))
            gap=float(separation.max());return dict(resolved_disjoint=gap>1e-8,separating_plane_gap_mm=gap*1000,all_component_vertices=len(points))
        except Exception as e:return dict(resolved_disjoint=False,resolution_error=repr(e))
    def audit(self,folder,out):
        summary=read(folder/'summary.json');identity=dict(query_sha256=summary['query_sha256'],path_sha256=summary['identity']['sha256'],
            script_sha256=sha(__file__),query_code_sha256=sha(ROOT/'scripts/paper_collision_containment.py'))
        if (out/'summary.json').exists():
            s=read(out/'summary.json');assert s['identity']==identity and sha(out/'records.json')==s['records_sha256'];return s
        out.mkdir(parents=True,exist_ok=True);d=load(folder/'queries.npz');source=load(ROOT/summary['identity']['path']);base=source['T_C_B0']
        assert sha(folder/'queries.npz')==identity['query_sha256'] and sha(ROOT/summary['identity']['path'])==identity['path_sha256']
        records=[];started=time.perf_counter()
        for sample,q in enumerate(d['q']):
            tr=self.robot.transforms(q)[0];before=len(records)
            for ni,name in enumerate(NAMES):
                rq=self.queries[name];rb=rq.regions;T=base@tr[name]@self.meshes[name]['origin'];inv=np.linalg.inv(T)
                verts=[v@T[:3,:3].T+T[:3,3] for v in rq.component_vertices];lo=np.array([v.min(0) for v in verts]);hi=np.array([v.max(0) for v in verts]);seeds=rb['seeds']@T[:3,:3].T+T[:3,3]
                for ci,c in enumerate(VEHICLE):
                    if d['intersection'][sample,ni*3+ci]:continue
                    car=self.queries[c];cb=car.regions;common=dict(sample=sample,link=name,car=c)
                    component_test(rq,car,lo,hi,seeds,common,'robot_in_car',records)
                    for ri in range(len(lo)):
                        possible=np.flatnonzero(np.all(cb['bbox_min']>=lo[ri]-1e-9,axis=1)&np.all(cb['bbox_max']<=hi[ri]+1e-9,axis=1))
                        for region in possible:
                            point=cb['seeds'][region]@inv[:3,:3].T+inv[:3,3]
                            records.append(dict(**common,direction='car_in_robot',inner_region=int(region),outer_region=ri,**rq.inside(point,ri)))
            for pi,(x,y) in enumerate(self.pairs):
                if d['intersection'][sample,42+pi]:continue
                for inner,outer in [(x,y),(y,x)]:
                    iq=self.queries[inner];oq=self.queries[outer];T=np.linalg.inv(tr[outer]@self.meshes[outer]['origin'])@tr[inner]@self.meshes[inner]['origin']
                    verts=[v@T[:3,:3].T+T[:3,3] for v in iq.component_vertices]
                    component_test(iq,oq,np.array([v.min(0) for v in verts]),np.array([v.max(0) for v in verts]),iq.regions['seeds']@T[:3,:3].T+T[:3,3],
                        dict(sample=sample,link=inner,car=outer),'self',records)
            for r in records[before:]:
                if r['ambiguous'] or r['inside_all_rays']:r['resolution']=self.resolve(r,tr,base)
        unresolved=[r for r in records if (r['ambiguous'] or r['inside_all_rays']) and not r.get('resolution',{}).get('resolved_disjoint',False)]
        write(out/'records.json',records)
        result=dict(identity=identity,configurations=len(d['q']),candidate_pairs=len(records),
            closed_inside=sum(r['closed_component'] and r['inside_all_rays'] for r in records),open_inside=sum(not r['closed_component'] and r['inside_all_rays'] for r in records),
            ambiguous=sum(r['ambiguous'] for r in records),resolved_separation=sum(r.get('resolution',{}).get('resolved_disjoint',False) for r in records),
            unresolved=len(unresolved),passed=not unresolved,seconds=time.perf_counter()-started,records_sha256=sha(out/'records.json'),
            limitation='Component parity and strict separation witnesses; open CAD is not a globally defined material solid')
        write(out/'summary.json',result);print('CONTAINMENT',folder.name,result['passed'],len(records),len(unresolved),flush=True);return result

def main():
    p=argparse.ArgumentParser();p.add_argument('--stage',choices=['initial','final','dense'],required=True);a=p.parse_args()
    index_file=OUT/('audit_'+a.stage)/'index.json';out=OUT/('containment_'+a.stage);out.mkdir(parents=True,exist_ok=True);index=read(out/'index.json') if (out/'index.json').exists() else {};scene=None
    while True:
        available=read(index_file) if index_file.exists() else {}
        for task,row in available.items():
            if task in index:continue
            folder=ROOT/row['directory'];s=read(folder/'summary.json')
            # Historical audits retain their original inclusion proof, including the two resolved rays.
            reused=historical_containment(folder)
            if not reused:
                for previous in ['initial','final']:
                    prior=OUT/('containment_'+previous)/'index.json'
                    if previous==a.stage or not prior.exists():continue
                    old=read(prior).get(task)
                    if old and old.get('directory'):
                        old_summary=read(ROOT/old['directory']/'summary.json')
                        if old_summary['identity']['query_sha256']==s['query_sha256']:reused=old;break
            if reused:
                index[task]=reused;write(out/'index.json',index);continue
            if scene is None:scene=ContainmentScene()
            result=scene.audit(folder,out/task);index[task]=dict(directory=str((out/task).relative_to(ROOT)),summary_sha256=sha(out/task/'summary.json'),passed=result['passed'])
            write(out/'index.json',index)
        done=(OUT/('audit_'+a.stage)/'completed.json').exists() or (a.stage=='initial' and (OUT/'audit_initial/audit.json').exists())
        if done and set(index)==set(available):break
        time.sleep(3)
    write(out/'completed.json',dict(status='COMPLETED',paths=len(index)))
if __name__=='__main__':main()
