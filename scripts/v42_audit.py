"""Saved path audit: source/visual surfaces and articulated interval bounds.

    Intervals are recursively split until 0/5/10/20 mm environment tests can be
    decided, and self surface separation is positive. Inconclusive leaves are
    failures to certify, never silently accepted. Raw meshes remain untouched.
"""
import argparse,itertools,time,json
import numpy as np
import fcl
from v42_common import *
from paper_collision_fcl_audit import bvh

class AuditScene:
    def __init__(self):
        started=time.perf_counter();self.robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
        self.meshes,adjacent=robot_meshes()
        self.self_pairs=[(x,y) for x,y in itertools.combinations(NAMES,2) if tuple(sorted((x,y))) not in adjacent]
        self.pairs=list(itertools.product(NAMES,VEHICLE))*2+self.self_pairs
        self.objects={n:fcl.CollisionObject(bvh(m['vertices'],m['faces'])) for n,m in self.meshes.items()}
        self.cars=[];self.lods=[];self.sources={}
        for c in VEHICLE:
            v,f,s=car_arrays(c);self.cars.append(fcl.CollisionObject(bvh(v,f)));del v,f
            v,f,ls=lod_arrays(c);self.lods.append(fcl.CollisionObject(bvh(v,f)));del v,f
            self.sources[c]=dict(source=s,lod=ls);print('LOADED',c,time.perf_counter()-started,flush=True)
        self.creq=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
        self.dreq=fcl.DistanceRequest(enable_nearest_points=False,enable_signed_distance=False)
        self.bounds=MotionBounds(self.robot,self.meshes,self.self_pairs);self.queries=0
    def base(self,T):
        inv=np.linalg.inv(T)
        for g in self.cars+self.lods:g.setTransform(fcl.Transform(inv[:3,:3],inv[:3,3]))
    def query(self,q):
        self.queries+=1;frames=self.robot.transforms(q)[0]
        for n,g in self.objects.items():
            T=frames[n]@self.meshes[n]['origin'];g.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
        pairs=[(self.objects[n],g) for collection in [self.cars,self.lods] for n in NAMES for g in collection]
        pairs += [(self.objects[x],self.objects[y]) for x,y in self.self_pairs]
        hits=[];dist=[]
        for x,y in pairs:
            hit=bool(fcl.collide(x,y,self.creq,fcl.CollisionResult()));hits.append(hit)
            d=0. if hit else float(fcl.distance(x,y,self.dreq,fcl.DistanceResult()))
            if not np.isfinite(d) or d< -1e-10:raise ValueError('Invalid distance')
            dist.append(max(0.,d))
        return np.array(dist),np.array(hits)

def audit(scene,data,out,identity,max_depth=16):
    if (out/'summary.json').exists():
        old=json.loads((out/'summary.json').read_text());assert old['identity']==identity;return old
    out.mkdir(parents=True,exist_ok=True);q=data['q'].astype(float);scene.base(data['T_C_B0']);start=time.perf_counter()
    records=[];leaves=[];node_indices=[]
    def evaluate(row,segment,alpha,node=False):
        d,h=scene.query(row);idx=len(records);records.append((row.copy(),d,h,segment,alpha,node));return idx
    for i,row in enumerate(q):
        node_indices.append(evaluate(row,i,0.,True))
        if i%100==0:print('NODES',identity['key'],i,len(q),flush=True)
    levels=np.array([0.,.005,.010,.020]);eps=1e-9
    def split(ia,ib,seg,ta,tb,depth):
        qa,da,ha,*_=records[ia];qb,db,hb,*_=records[ib]
        bound=scene.bounds.pair_displacement(qb-qa)*.5
        lower=np.maximum(0.,np.minimum(da,db)-bound-eps)
        observed=np.minimum(da,db)
        env_low=np.array([lower[:21].min(),lower[21:42].min()]);env_seen=np.array([observed[:21].min(),observed[21:42].min()])
        decided=np.all((env_low[:,None]>levels[None,:]) | (env_seen[:,None]<=levels[None,:]))
        self_decided=lower[42:].min()>0 or (ha[42:]|hb[42:]).any()
        if (decided and self_decided) or depth>=max_depth or (ha|hb).any():
            leaves.append(dict(segment=seg,a=ta,b=tb,depth=depth,source_lower_m=float(lower[:21].min()),lod_lower_m=float(lower[21:42].min()),
                self_lower_m=float(lower[42:].min()),sampled_hit=bool((ha|hb).any()),unresolved=bool(not(decided and self_decided) and not(ha|hb).any())))
            return
        tm=(ta+tb)/2;im=evaluate((qa+qb)/2,seg,tm)
        split(ia,im,seg,ta,tm,depth+1);split(im,ib,seg,tm,tb,depth+1)
    for i in range(len(q)-1):split(node_indices[i],node_indices[i+1],i,0.,1.,0)
    Q=np.array([r[0] for r in records]);D=np.array([r[1] for r in records]);H=np.array([r[2] for r in records]);node=np.array([r[5] for r in records])
    results={}
    for name,sl in [('source',slice(0,21)),('lod',slice(21,42)),('self',slice(42,None))]:
        di=D[:,sl];hi=H[:,sl];ii,kk=np.unravel_index(di.argmin(),di.shape);global_k=kk+(sl.start or 0)
        lower=min((r[name+'_lower_m'] for r in leaves),default=float(di.min()))
        results[name]=dict(node_intersections=int(hi[node].any(1).sum()),intermediate_intersections=int(hi[~node].any(1).sum()),
            sampled_min_mm=float(di.min()*1000),interval_lower_mm=float(lower*1000),
            minimum_record=int(ii),minimum_pair=list(scene.pairs[global_k]),
            margins={str(int(m*1000)):bool(not hi.any() and lower>m) for m in (levels if name!='self' else [0.])})
    np.savez_compressed(out/'queries.npz',q=Q,distance_m=D,intersection=H,node=node,segment=np.array([r[3] for r in records]),alpha=np.array([r[4] for r in records]))
    write(out/'intervals.json',leaves)
    result=dict(identity=identity,nodes=len(q),queries=len(records),interval_leaves=len(leaves),unresolved_leaves=sum(r['unresolved'] for r in leaves),
        seconds=time.perf_counter()-start,results=results,source_lod_hit_disagreements=int((H[:,:21]!=H[:,21:42]).sum()),
        query_sha256=sha(out/'queries.npz'),scope='Floating-point conservative surface-motion bounds for linear joint interpolation; closed-component inclusion separately checked; no full-station certification')
    write(out/'summary.json',result);print('RESULT',identity['key'],json.dumps(results),flush=True);return result

def main():
    p=argparse.ArgumentParser();p.add_argument('--method',choices=['flow','numeric'],default='flow');p.add_argument('--output',type=Path,required=True)
    p.add_argument('--paths',nargs='*');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    rows=[r for r in cohort() if r['key'].startswith(a.method+'_')]
    if a.paths:rows=[dict(key=Path(p).parent.name,path=p,sha256=sha(p),old_success=None) for p in a.paths]
    write(a.output/'manifest.json',dict(script_sha256=sha(__file__),common_sha256=sha(ROOT/'scripts/v42_common.py'),rows=rows,
        margins_mm=[0,5,10,20],main_candidate_margin_mm=20,margin_role='Nominal algorithm clearance, not a field-calibrated safety distance'))
    scene=AuditScene();results=[]
    for row in rows:
        identity=dict(row,script_sha256=sha(__file__),common_sha256=sha(ROOT/'scripts/v42_common.py'))
        results.append(audit(scene,load(ROOT/row['path']),a.output/row['key'],identity))
        write(a.output/'partial.json',results)
    write(a.output/'audit.json',dict(status='COMPLETED',sources=scene.sources,paths=results))

if __name__=='__main__':main()
