"""Single atomic index publisher for the task-disjoint FCL validation workers."""
import time
from v5_common import *
while True:
    initial_index={};new=[];final={};dense={};validated={}
    for row in population():
        task=row['task'];folder=ROOT/'results/v42/audit_flow'/('flow_'+task) if row['reused'] else OUT/'audit_initial'/task
        if (folder/'summary.json').exists():
            s=read(folder/'summary.json');initial_index[task]=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'),reused=row['reused'])
            if not row['reused']:new.append(s)
        p=OUT/'validation_records'/(task+'.json')
        if p.exists():
            r=read(p)
            if 'final' in r:final[task]=r['final']
            if 'dense' in r:dense[task]=r['dense']
            if 'validation' in r:validated[task]=r['validation']
    write(OUT/'audit_initial/index.json',initial_index);write(OUT/'audit_final/index.json',final);write(OUT/'audit_dense/index.json',dense);write(OUT/'validation_index.json',validated)
    if len(initial_index)==162:
        write(OUT/'audit_initial/audit.json',dict(status='COMPLETED',paths=new,reused_paths=33,index=initial_index))
        write(OUT/'audit_initial/completed.json',dict(status='COMPLETED',paths=162))
    if len(validated)==162:
        for stage,index in [('final',final),('dense',dense)]:write(OUT/('audit_'+stage)/'completed.json',dict(status='COMPLETED',paths=len(index)))
        if len(initial_index)==162:break
    time.sleep(3)
