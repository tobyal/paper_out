"""Task-disjoint IO routing around the unchanged supplemental validator."""
import argparse,subprocess,time,os
from v5_common import *
p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--workers',type=int,default=4);p.add_argument('--shard',type=int);a=p.parse_args()
out=OUT/'supplements'/a.name;cfg=read(out/'config.json');assert cfg['source_sha256']==sha(ROOT/'scripts/v5_supplement.py')
selected=read(out/'selected.json');tasks=sorted(selected)
if a.shard is not None:
    import v5_supplement as implementation
    assigned=set(tasks[a.shard::a.workers]);original_read=implementation.read;original_write=implementation.write
    def routed_read(path):
        path=Path(path)
        if path==out/'selected.json':return {t:selected[t] for t in tasks if t in assigned}
        if path==out/'validation_index.json':
            prior=original_read(path) if path.exists() else {}
            for task in assigned:
                record=out/'parallel_validation_records'/(task+'.json')
                if record.exists():prior[task]=original_read(record)
            return {t:r for t,r in prior.items() if t in assigned}
        return original_read(path)
    def routed_write(path,data):
        path=Path(path)
        if path==out/'validation_index.json':
            for task,row in data.items():
                assert task in assigned;original_write(out/'parallel_validation_records'/(task+'.json'),row)
        elif path==out/'simulation_queue.json':original_write(out/'parallel_queues'/(str(a.shard)+'.json'),data)
        elif path==out/'validated.json':original_write(out/'parallel_completed'/(str(a.shard)+'.json'),data)
        else:original_write(path,data)
    implementation.read=routed_read;implementation.write=routed_write
    implementation.validate(None,out,dict(cfg,tasks=sorted(assigned)))
else:
    started=time.time();children=[]
    for shard in range(a.workers):
        stream=(out/('validate_parallel_'+str(shard)+'.log')).open('a')
        child=subprocess.Popen(['envs/geometry/bin/python','-u',__file__,'--name',a.name,'--workers',str(a.workers),'--shard',str(shard)],stdout=stream,stderr=subprocess.STDOUT,env=os.environ.copy());children.append((child,stream))
    while True:
        index={p.stem:read(p) for p in (out/'parallel_validation_records').glob('*.json')};queue=[]
        for source in sorted((out/'parallel_queues').glob('*.json')):
            for entry in read(source)['tasks']:queue.append(dict(entry,capture_stride=0))
        assert len({e['task'] for e in queue})==len(queue)
        complete=all(child.poll() is not None for child,stream in children)
        assert all(child.poll() in [None,0] for child,stream in children),'Parallel validation worker failed; logs preserved'
        write(out/'validation_index.json',index);write(out/'simulation_queue.json',dict(complete=complete,tasks=queue))
        if complete:
            assert set(index)==set(tasks)
            assert {e['task'] for e in queue}=={t for t,r in index.items() if r['status']=='DENSE_READY'}
            break
        time.sleep(3)
    for child,stream in children:stream.close()
    write(out/'validated.json',dict(status='COMPLETED',attempts=len(tasks),geometry_accepted=len(queue),workers=a.workers,wrapper_sha256=sha(__file__)))
    write(out/'validate_completed.json',dict(status='COMPLETED',started_unix=started,finished_unix=time.time(),source_sha256=sha(__file__),validator_sha256=cfg['source_sha256']))
