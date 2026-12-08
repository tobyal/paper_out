"""Recheck saved FCL evidence and complete interval coverage for final commands."""
import numpy as np
from v5_common import *
final=read(OUT/'final_selection.json');records=[]
for row in final['selection']:
    for stage,key,pathkey in [('path','final_audit','path'),('dense','dense_audit','dense_reference')]:
        folder=ROOT/row[key];s=read(folder/'summary.json');query=load(folder/'queries.npz');reference=load(ROOT/row[pathkey])
        assert sha(folder/'queries.npz')==s['query_sha256']
        assert np.array_equal(query['q'][query['node']],reference['q'])
        original=load(ROOT/s['identity']['path']);assert np.array_equal(original['T_C_B0'],reference['T_C_B0'])
        assert not query['intersection'].any() and query['distance_m'][:,:42].min()>.020 and query['distance_m'][:,42:].min()>0
        intervals=read(folder/'intervals.json');by_segment={}
        for leaf in intervals:
            assert leaf['source_lower_m']>.020 and leaf['lod_lower_m']>.020 and leaf['self_lower_m']>0
            by_segment.setdefault(leaf['segment'],[]).append(leaf)
        assert set(by_segment)==set(range(len(reference['q'])-1))
        for leaves in by_segment.values():
            leaves.sort(key=lambda x:x['a']);assert leaves[0]['a']==0 and leaves[-1]['b']==1
            assert all(a['b']==b['a'] for a,b in zip(leaves,leaves[1:]))
        records.append(dict(task=row['task'],stage=stage,nodes=len(reference['q']),queries=len(query['q']),leaves=len(intervals),query_sha256=s['query_sha256']))
write(OUT/'geometry_evidence_verification.json',dict(status='PASSED',finalized=final['finalized'],tasks=len(final['selection']),audit_records=len(records),
    source_sha256=sha(__file__),checks='Exact command-node identity, same robot-to-CAD base transform, zero saved FCL intersections, 20 mm source and LOD, positive self distance, complete nonoverlapping linear-q interval coverage',records=records))
print('GEOMETRY EVIDENCE PASSED',len(final['selection']),len(records),flush=True)
