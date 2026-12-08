"""Compact, evidence-only progress snapshot for the running V5 queues."""
from collections import Counter
from v5_common import *
state=dict(population=162,base_reused=33)
initial_paths=list((OUT/'initial').glob('*/mesh_on/metrics.json'));state['new_initial_saved']=len(initial_paths);state['new_initial_success']=sum(read(p)['success'] for p in initial_paths)
for name in ['audit_initial','audit_final','audit_dense','containment_initial','containment_final','containment_dense']:
    p=OUT/name/'index.json';state[name]=len(read(p)) if p.exists() else 0
if (OUT/'selected.json').exists():state['selected']=dict(Counter(r['kind'] for r in read(OUT/'selected.json').values()))
if (OUT/'validation_index.json').exists():
    v=list(read(OUT/'validation_index.json').values());state['dense_ready']=sum(r['status']=='DENSE_READY' for r in v);state['dense_tcp_fail']=sum(r.get('dense_pose_status')=='FAILED' for r in v)
paths=list((OUT/'validation').glob('*/isaac/validation.json'));state['isaac_completed']=len(paths);state['isaac_passed']=sum(read(p)['status']=='PASSED' for p in paths)
state['isaac_states']=sum(read(p)['sample_count'] for p in paths)
write(OUT/'progress.json',state);print(json.dumps(state,ensure_ascii=False,indent=2))
