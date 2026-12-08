"""Publish only independently geometry-accepted, identical dense replay commands."""
import time
from v5_common import *
out=OUT/'simulation_queue.json';tasks=[];seen=set();representatives=set()
if out.exists():
    existing=read(out);tasks=existing['tasks'];seen={r['task'] for r in tasks};representatives={r['task'][:3] for r in tasks if r['capture_stride']}
while True:
    validations=read(OUT/'validation_index.json') if (OUT/'validation_index.json').exists() else {}
    ci=read(OUT/'containment_final/index.json') if (OUT/'containment_final/index.json').exists() else {}
    cd=read(OUT/'containment_dense/index.json') if (OUT/'containment_dense/index.json').exists() else {}
    for task,v in validations.items():
        if task in seen or v['status']!='DENSE_READY' or task not in ci or task not in cd:continue
        if not ci[task]['passed'] or not cd[task]['passed']:continue
        reference=ROOT/v['dense_reference'];assert sha(reference)==v['reference_sha256']
        capture=5 if task[:3] not in representatives else 0
        if capture:representatives.add(task[:3])
        tasks.append(dict(task=task,reference=v['dense_reference'],reference_sha256=v['reference_sha256'],output='results/v5/validation/'+task+'/isaac',capture_stride=capture,
            dense_precheck=v['dense_pose_status'],containment_final=ci[task],containment_dense=cd[task]))
        seen.add(task);print('SIMULATION READY',task,v['dense_states'],v['dense_pose_status'],flush=True)
    complete=all((OUT/f'containment_{s}/completed.json').exists() for s in ['final','dense']) and (OUT/'audit_dense/completed.json').exists()
    write(out,dict(complete=complete,tasks=tasks,capture_policy='First geometry-accepted task per robot in validated queue order, including any later TCP failures'))
    if complete:break
    time.sleep(3)
