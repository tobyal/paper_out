"""Exhaustive layered reachability on the union of identity-checked V5 pools."""
import time
import numpy as np
from scipy.spatial.distance import cdist
from v5_common import ROOT, OUT, read, write, load, sha, initial, population
from v5_supplement import row_for

NEW = ROOT/'results/v51'
SCALE = np.r_[.020, np.repeat(np.deg2rad(7.),6)]

def inputs(task):
    base = next(row for row in population() if row['task']==task)
    roots = [OUT] + [p for p in sorted((OUT/'supplements').glob('*175_seed1*')) if (p/'initial'/task/'candidates.npz').exists()]
    assert len(roots)==3
    q, valid, provenance, flags = [], [], [], []
    for root in roots:
        row = initial(base) if root==OUT else row_for(task,root)
        path = ROOT/row['pool']
        pool = load(path)
        mask_dir = root/'reselection'/task
        mask = load(mask_dir/'mask.npz')
        m = read(mask_dir/'metrics.json')
        assert sha(path)==row['pool_sha256']==m['identity']['pool_sha256']
        assert sha(ROOT/base['target'])==m['identity']['target_sha256']==base['target_sha256']
        assert not m['mask_incomplete'] and m['mask_nodes_checked']==int(mask['eligible'].sum())
        assert np.all(~mask['forbidden'] <= mask['eligible'])
        q.append(pool['q'])
        valid.append(~mask['forbidden'])
        eligible=mask['eligible']
        zero=eligible & ~pool['self_collision'] & ~pool['environment_collision']
        flags.append(np.stack([eligible,zero,eligible & pool['self_collision'],eligible & pool['environment_collision']]))
        provenance.append(dict(source=str(path.relative_to(ROOT)),pool_sha256=row['pool_sha256'],mask_sha256=sha(mask_dir/'mask.npz'),k=len(pool['q']),missing_pose=int((~eligible.any(0)).sum()),missing_clear=int(mask['forbidden'].all(0).sum()),reason=m['reason']))
    return base,np.concatenate(q),np.concatenate(valid),np.concatenate(flags,axis=1),provenance

def search(q, valid):
    # Distance <= 1 is exactly both V5 joint-step limits. No angular wrapping.
    indices=[np.flatnonzero(x) for x in valid.T]
    parents=[]; layers=[]; prev_cost=None
    for j, rows in enumerate(indices):
        cost=np.zeros(len(rows)) if j==0 else np.full(len(rows),np.inf)
        parent=np.full(len(rows),-1,int)
        nearest=None; best_axis=None
        if j and len(rows) and len(indices[j-1]):
            left=q[indices[j-1],j-1].astype(float)
            right=q[rows,j].astype(float)
            distances=cdist(left/SCALE,right/SCALE,metric='chebyshev')
            a,b=np.unravel_index(distances.argmin(),distances.shape)
            nearest=float(distances[a,b]);best_axis=int(np.argmax(abs(right[b]-left[a])/SCALE))
            totals=np.maximum(prev_cost[:,None],distances)
            parent=totals.argmin(axis=0);cost=totals[parent,np.arange(len(rows))]
        layers.append(dict(node=j,candidates=len(rows),reachable=int((cost<=1).sum()),nearest_previous_ratio=nearest,nearest_limiting_axis=best_axis))
        parents.append(parent);prev_cost=cost
    bottleneck=float(prev_cost.min()) if len(prev_cost) and np.isfinite(prev_cost.min()) else None
    path=None
    if bottleneck is not None:
        idx=int(prev_cost.argmin());selected=[]
        for j in reversed(range(len(indices))):
            selected.append(indices[j][idx]);idx=parents[j][idx]
        path=q[np.array(selected[::-1]),np.arange(len(indices))]
    return layers,bottleneck,path

def main():
    accepted={r['task'] for r in read(OUT/'final_selection.json')['selection']}
    for row in population():
        task=row['task']
        if task in accepted:continue
        start=time.perf_counter()
        base,q,valid,flags,provenance=inputs(task)
        layers,ratio,path=search(q,valid)
        for j,layer in enumerate(layers):
            layer.update({key:int(flags[k,:,j].sum()) for k,key in enumerate(['pose','source_zero_clear','self_rejections','source_environment_rejections'])})
        folder=NEW/'graph'/task
        folder.mkdir(parents=True,exist_ok=True)
        if path is not None:np.savez_compressed(folder/'minimax_chain.npz',q=path)
        write(folder/'result.json',dict(task=task,layers=layers,pools=provenance,ratio=ratio,seconds=time.perf_counter()-start,script_sha256=sha(__file__)))
        print(task, 'n',len(layers),'gaps',sum(l['candidates']==0 for l in layers),'ratio',ratio,flush=True)

if __name__=='__main__':main()
