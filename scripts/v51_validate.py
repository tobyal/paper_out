"""Validate the selected supplemental command, original target chain and coarse path."""
import argparse
import numpy as np
from v42_audit import AuditScene, audit
from v5_containment import ContainmentScene
from v5_common import ROOT, read, write, load, sha, clear, population
from industrial_cppflow.geometry import tool_poses, slerp, angular_distance

def main():
    p=argparse.ArgumentParser()
    p.add_argument('task')
    a=p.parse_args()
    base=ROOT/'results/v51'
    selected=read(base/'commands'/a.task/'selected.json')
    assert selected['accepted']
    reference=ROOT/selected['reference']
    assert sha(reference)==selected['reference_sha256']
    data=load(reference)
    task=next(row for row in population() if row['task']==a.task)
    original=load(ROOT/task['target'])
    assert sha(ROOT/task['target'])==selected['target_sha256']==task['target_sha256']
    for key in ['T_F_TCP','T_C_B0','T_C_O']:assert np.array_equal(original[key],data[key])
    tcp=tool_poses(original['target'],original['T_F_TCP'])
    expected=[]
    for i,t in data['sample_mapping']:
        i=int(i);expected.append(np.r_[tcp[i,:3]*(1-t)+tcp[i+1,:3]*t,slerp(tcp[i,3:],tcp[i+1,3:],t)])
    expected=np.asarray(expected)
    assert np.allclose(expected[:,:3],data['nominal_tcp_target'][:,:3],rtol=0,atol=1e-12)
    assert np.max(angular_distance(expected[:,3:],data['nominal_tcp_target'][:,3:]))<1e-6
    assert np.array_equal(data['nominal_tcp_target'][data['node_indices'],:3],tcp[:,:3])
    delta=np.abs(np.diff(data['q'].astype(float),axis=0))
    assert delta[:,0].max()<=.002 and delta[:,1:].max()<=np.deg2rad(.5)
    folder=base/'validation'/a.task;folder.mkdir(parents=True,exist_ok=True)
    coarse=folder/'original_nodes.npz'
    np.savez_compressed(coarse,q=data['q'][data['node_indices']],T_C_B0=data['T_C_B0'])
    scene=AuditScene();records={}
    for label,path in [('original_nodes',coarse),('commands',reference)]:
        location=folder/(label+'_fcl')
        s=audit(scene,load(path),location,dict(key=a.task+'_'+label,path=str(path.relative_to(ROOT)),sha256=sha(path),audit_code_sha256=sha(ROOT/'scripts/v42_audit.py')))
        records[label]=dict(clear=clear(s),summary_sha256=sha(location/'summary.json'))
        if clear(s):
            query=load(location/'queries.npz')
            q=load(path)['q']
            assert sha(location/'queries.npz')==s['query_sha256']
            assert np.array_equal(query['q'][query['node']],q) and not query['intersection'].any()
            leaves=read(location/'intervals.json')
            endpoints={}
            for leaf in leaves:
                assert leaf['source_lower_m']>.020 and leaf['lod_lower_m']>.020 and leaf['self_lower_m']>0
                endpoints.setdefault(leaf['segment'],[]).append((leaf['a'],leaf['b']))
            assert set(endpoints)==set(range(len(q)-1))
            for spans in endpoints.values():
                spans.sort();assert spans[0][0]==0 and spans[-1][1]==1 and all(x[1]==y[0] for x,y in zip(spans,spans[1:]))
        write(folder/'verification.json',records)
    if not all(v['clear'] for v in records.values()):return
    inclusion=ContainmentScene()
    for label in records:
        result=inclusion.audit(folder/(label+'_fcl'),folder/(label+'_containment'))
        records[label]['containment']=result['passed']
    write(folder/'verification.json',records)
    if all(r['containment'] for r in records.values()):
        write(folder/'queue.json',dict(complete=True,tasks=[dict(task=a.task,reference=selected['reference'],reference_sha256=sha(reference),output=str((folder/'isaac').relative_to(ROOT)),capture_stride=0)]))
if __name__=='__main__':main()
