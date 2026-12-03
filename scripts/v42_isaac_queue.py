"""Actual new repaired-path Isaac replays; preserves prior runs and input identities."""
import argparse,os,time,subprocess,json
from pathlib import Path
from v42_common import *
p=argparse.ArgumentParser();p.add_argument('--keys',nargs='+',required=True);a=p.parse_args()
python='/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh'
records=json.loads((OUT/'isaac_queue.json').read_text()) if (OUT/'isaac_queue.json').exists() else []
for key in a.keys:
    folder=OUT/'validation'/key;reference=folder/'dense/reference.npz';out=folder/'isaac'
    limit=time.monotonic()+3600
    while not (folder/'dense/dense_validation.json').exists():
        if time.monotonic()>limit:raise TimeoutError('Dense input not ready: '+key)
        time.sleep(5)
    dense=json.loads((folder/'dense/dense_validation.json').read_text())
    if dense['pose_status']!='PASSED':raise ValueError('Dense TCP error: '+key)
    if (out/'validation.json').exists():
        measured=load(out/'measurements.npz');ref=load(reference)
        assert np.array_equal(measured['q'],ref['q']) and np.array_equal(measured['reference'],ref['poses'])
        prior=[r for r in records if r['key']==key and r.get('exit_code')==0]
        assert prior and prior[-1]['reference_sha256']==sha(reference)
        print('ISAAC REUSED',key,flush=True)
        continue
    if out.exists() and any(out.iterdir()):raise FileExistsError('Partial replay preserved; use a fresh replay output before updating the queue: '+str(out))
    command=[python,'scripts/isaac_validate_robot.py','--urdf','assets/assumption_robot/robot.urdf','--reference',str(reference),
        '--output-root',str(out),'--station-usd','assets/station_debug/station_visual.usda','--capture-stride','5','--batch-exit']
    entry=dict(key=key,reference_sha256=sha(reference),command=command,started_unix=time.time());records.append(entry)
    write(OUT/'isaac_queue.json',records)
    with (OUT/'logs'/('isaac_'+key+'.log')).open('a') as f:
        entry['exit_code']=subprocess.run(command,env=dict(os.environ,CUDA_VISIBLE_DEVICES='0',OMP_NUM_THREADS='4'),stdout=f,stderr=subprocess.STDOUT).returncode
    entry['finished_unix']=time.time();write(OUT/'isaac_queue.json',records)
    if entry['exit_code']:raise RuntimeError('Isaac failed: '+key)
    print('ISAAC FINISHED',key,flush=True)
