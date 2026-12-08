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
state['supplements']={}
for folder in sorted((OUT/'supplements').glob('*')):
    if not (folder/'config.json').exists():continue
    cfg=read(folder/'config.json');plans=list((folder/'initial').glob('*/mesh_on/metrics.json'));sim=list((folder/'validation').glob('*/isaac/validation.json'))
    state['supplements'][folder.name]=dict(tasks=len(cfg['tasks']),initial_saved=len(plans),initial_success=sum(read(p)['success'] for p in plans),
        selected=len(read(folder/'selected.json')) if (folder/'selected.json').exists() else 0,
        geometry_accepted=sum(r.get('status')=='DENSE_READY' for r in read(folder/'validation_index.json').values()) if (folder/'validation_index.json').exists() else 0,
        simulated=len(sim),simulation_passed=sum(read(p)['status']=='PASSED' for p in sim))
write(OUT/'progress.json',state);print(json.dumps(state,ensure_ascii=False,indent=2))
