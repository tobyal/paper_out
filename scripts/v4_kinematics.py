"""Focused V4.1 supplements using the existing resumable V3 batch driver."""
import argparse, os, subprocess, sys, time
from pathlib import Path
from industrial_cppflow.io import read_json, write_json, sha256


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--suite',choices=['optimization','confirmation'],required=True)
    p.add_argument('--code-root',default='results/v4/code_20261129')
    a=p.parse_args(); root=Path('results/v4'); logs=root/'logs'; logs.mkdir(parents=True,exist_ok=True)
    code=Path(a.code_root).resolve(); env=dict(os.environ,PYTHONPATH=str(code/'src'))
    jobs=([('optimization_'+name,'R12',[1,3],flags) for name,flags in
           [('flange',[]),('tcp',['--tcp-residual']),('improved',['--tcp-residual','--stable-pose'])]]
          if a.suite=='optimization' else
          [('confirmation_all162','ALL',[1],['--tcp-residual','--stable-pose'])])
    state=dict(driver_sha256=sha256(__file__),suite=a.suite,jobs=[],
               note='All outcomes retained; shared A6000; no new training; V3 cohorts remain separate')
    for name,robot,seeds,flags in jobs:
        command=[sys.executable,str(code/'scripts/v3_batch.py'),'--code-root',str(code),
                 '--checkpoint-root','checkpoints/abb_v2_capacity12_100k_seed0',
                 '--output-root',str(root/name),'--robot',robot,'--seeds',*map(str,seeds),
                 '--budget','50',*flags,'--resume']
        record=dict(name=name,command=command,started_unix=time.time());state['jobs'].append(record)
        write_json(root/(a.suite+'_queue.json'),state);print('START',name,flush=True)
        with (logs/(name+'.log')).open('a') as stream:
            record['exit_code']=subprocess.run(command,env=env,stdout=stream,stderr=subprocess.STDOUT).returncode
        record['finished_unix']=time.time();write_json(root/(a.suite+'_queue.json'),state)
        if record['exit_code']:raise RuntimeError(name)
        ledger=read_json(root/name/'ledger.json')
        if ledger['completed_runs']!=ledger['planned_runs']:raise RuntimeError('Incomplete '+name)
        print('FINISHED',name,flush=True)


if __name__=='__main__':main()
