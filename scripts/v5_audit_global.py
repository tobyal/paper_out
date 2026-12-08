"""Reuse witnessed whole-path threshold failures during bounded exact audits.

Once any actual query violates a threshold, that threshold cannot pass the
whole path. Other thresholds and self pairs still require their original bounds.
"""
import time,json
import numpy as np
from v42_common import *
from v42_audit import AuditScene

def audit(scene,data,out,identity,max_depth=16,max_seconds=600,max_queries=4096):
    if (out/'summary.json').exists():
        old=json.loads((out/'summary.json').read_text());assert old['identity']==identity;return old
    out.mkdir(parents=True,exist_ok=True);q=data['q'].astype(float);scene.base(data['T_C_B0']);start=time.perf_counter()
    records=[];leaves=[];node_indices=[];observed_global=np.full(57,np.inf);hit_global=np.zeros(57,bool)
    def evaluate(row,segment,alpha,node=False):
        idx=len(records)
        if node or idx%64==0:write(out/'progress.json',dict(query_pending=idx,segment=segment,alpha=alpha,node=node,seconds=time.perf_counter()-start))
        d,h=scene.query(row);records.append((row.copy(),d,h,segment,alpha,node))
        observed_global[:]=np.minimum(observed_global,d);hit_global[:]|=h
        if node or idx%64==0:write(out/'progress.json',dict(completed_queries=len(records),segment=segment,alpha=alpha,node=node,seconds=time.perf_counter()-start,
            source_min_mm=float(d[:21].min()*1000),lod_min_mm=float(d[21:42].min()*1000),self_min_mm=float(d[42:].min()*1000)))
        return idx
    for i,row in enumerate(q):
        node_indices.append(evaluate(row,i,0.,True))
        if i%100==0:print('NODES',identity['key'],i,len(q),flush=True)
    np.savez_compressed(out/'saved_node_queries.npz',q=q,distance_m=np.array([r[1] for r in records]),intersection=np.array([r[2] for r in records]))
    levels=np.array([0.,.005,.010,.020]);eps=1e-9
    def split(ia,ib,seg,ta,tb,depth):
        qa,da,ha,*_=records[ia];qb,db,hb,*_=records[ib]
        bound=scene.bounds.pair_displacement(qb-qa)*.5
        lower=np.maximum(0.,np.minimum(da,db)-bound-eps)
        observed=np.minimum(da,db)
        env_low=np.array([lower[:21].min(),lower[21:42].min()]);env_seen=np.array([observed[:21].min(),observed[21:42].min()])
        global_env=np.array([observed_global[:21].min(),observed_global[21:42].min()])
        decided=np.all((env_low[:,None]>levels[None,:]) | (global_env[:,None]<=levels[None,:]+eps))
        self_decided=lower[42:].min()>0 or observed_global[42:].min()<=eps or hit_global[42:].any()
        budget_limited=time.perf_counter()-start>=max_seconds or len(records)>=max_queries
        if (decided and self_decided) or depth>=max_depth or (ha|hb).any() or budget_limited:
            leaves.append(dict(segment=seg,a=ta,b=tb,depth=depth,source_lower_m=float(lower[:21].min()),lod_lower_m=float(lower[21:42].min()),
                self_lower_m=float(lower[42:].min()),sampled_hit=bool((ha|hb).any()),budget_limited=bool(budget_limited and not(decided and self_decided)),numerical_guard_rejection=bool(observed[42:].min()<=eps or np.any((env_seen[:,None]>levels[None,:]) & (env_seen[:,None]<=levels[None,:]+eps))),unresolved=bool(not(decided and self_decided) and not(ha|hb).any())))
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
        seconds=time.perf_counter()-start,numerical_guard_m=eps,numerical_guard_leaves=sum(r['numerical_guard_rejection'] for r in leaves),guard_implementation_sha256=sha(__file__),global_threshold_witness_reuse=True,
        offline_interval_budget=dict(max_seconds=max_seconds,max_queries=max_queries,budget_limited_leaves=sum(r['budget_limited'] for r in leaves)),results=results,source_lod_hit_disagreements=int((H[:,:21]!=H[:,21:42]).sum()),
        query_sha256=sha(out/'queries.npz'),scope='Floating-point conservative surface-motion bounds for linear joint interpolation; closed-component inclusion separately checked; no full-station certification')
    write(out/'summary.json',result);print('RESULT',identity['key'],json.dumps(results),flush=True);return result

