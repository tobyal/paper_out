"""Feed primary and separately identified rescue attempts to one live Isaac session."""
import time
from v5_common import *
out=OUT/'simulation_queue.json';prior=read(out) if out.exists() else dict(tasks=[])
tasks=prior['tasks'];seen={r['task'] for r in tasks};representatives={r['task'][:3] for r in tasks if r.get('capture_stride') and '__' not in r['task']}
while True:
    validations=read(OUT/'validation_index.json') if (OUT/'validation_index.json').exists() else {}
    ci=read(OUT/'containment_final/index.json') if (OUT/'containment_final/index.json').exists() else {}
    cd=read(OUT/'containment_dense/index.json') if (OUT/'containment_dense/index.json').exists() else {}
    for task,v in validations.items():
        if task in seen or v['status']!='DENSE_READY' or task not in ci or task not in cd or not ci[task]['passed'] or not cd[task]['passed']:continue
        assert sha(ROOT/v['dense_reference'])==v['reference_sha256'];capture=5 if task[:3] not in representatives else 0
        if capture:representatives.add(task[:3])
        tasks.append(dict(task=task,version='primary',reference=v['dense_reference'],reference_sha256=v['reference_sha256'],output='results/v5/validation/'+task+'/isaac',
            capture_stride=capture,dense_precheck=v['dense_pose_status'],containment_final=ci[task],containment_dense=cd[task]));seen.add(task)
        print('PRIMARY READY',task,flush=True)
    queues=sorted((OUT/'supplements').glob('*/simulation_queue.json'))
    if (OUT/'representative_queue.json').exists():queues.append(OUT/'representative_queue.json')
    for source in queues:
        version=source.parent.name if source.name=='simulation_queue.json' else 'representative'
        for entry in read(source)['tasks']:
            key=version+'__'+entry['task']
            if key in seen:continue
            assert sha(ROOT/entry['reference'])==entry['reference_sha256']
            tasks.append(dict(entry,task=key,original_task=entry['task'],version=version,source_queue=str(source.relative_to(ROOT))));seen.add(key)
            print('SUPPLEMENT READY',key,flush=True)
    complete=(OUT/'close_simulation_queue.json').exists()
    if complete:
        assert (OUT/'audit_dense/completed.json').exists() and all(read(q)['complete'] for q in queues)
        assert read(OUT/'close_simulation_queue.json')['expected_attempts']==len(tasks)
    write(out,dict(complete=complete,tasks=tasks,capture_policy='Primary first accepted per robot; rescue and final representative attempts explicitly versioned'))
    if complete:break
    time.sleep(3)
