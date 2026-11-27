"""Resumable phase dispatcher. Missing calibration blocks only dependent branches.

This orchestrator reports actual completion; it does not change missing fields
to verified or schedule fake industrial experiments.
"""
import argparse,subprocess,sys,os
from pathlib import Path
from datetime import datetime,timezone
from industrial_cppflow.io import read_json,write_json
from industrial_cppflow.robot import require_verified,CalibrationMissing

def main():
    p=argparse.ArgumentParser();p.add_argument('--stage',type=int,nargs='+',choices=range(8));p.add_argument('--from-stage',type=int,default=0)
    p.add_argument('--profile',choices=['smoke','pilot','full'],default='pilot');p.add_argument('--resume',action='store_true')
    p.add_argument('--scope',choices=['industrial_nominal','verified_industrial'],default='industrial_nominal')
    p.add_argument('--station-config',default='configs/assumption/station_nominal_v2.json')
    p.add_argument('--tool-length-m',type=float,default=0.,help='Explicit preregistered nominal sensitivity scenario')
    p.add_argument('--urdf',default='assets/assumption_robot/robot.urdf')
    p.add_argument('--checkpoint-root',default='checkpoints/abb_debug_100k_seed0')
    p.add_argument('--lm-damping',type=float,default=1e-6)
    p.add_argument('--isaac-python',default='/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh')
    p.add_argument('--robot-config',default='configs/verified/abb.json');p.add_argument('--data-root',default='data/raw/涂装工站')
    p.add_argument('--processed-root',default='data/processed');p.add_argument('--analysis-root',default='data/analysis')
    p.add_argument('--robot');p.add_argument('--window');p.add_argument('--mode',choices=['fixed_original','free_7dof'],default='free_7dof')
    p.add_argument('--scene',choices=['self_only','vehicle_env','kinematics_debug'])
    p.add_argument('--seed',type=int,default=0);p.add_argument('--budget',type=float,default=60)
    p.add_argument('--gpu',default='0');p.add_argument('--device',choices=['cuda','cpu'],default='cuda')
    p.add_argument('--output-root',default='results/pipeline');a=p.parse_args()
    if a.scope=='industrial_nominal':
        from industrial_cppflow.nominal_pipeline import run_nominal_pipeline
        run_nominal_pipeline(a);return
    a.scene=a.scene or 'self_only'
    stamp=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ');out=Path(a.output_root)/stamp;out.mkdir(parents=True)
    write_json(out/'config.json',vars(a));env=dict(os.environ,CUDA_VISIBLE_DEVICES=a.gpu if a.device=='cuda' else '',OMP_NUM_THREADS='4',MKL_NUM_THREADS='4')
    stages=a.stage if a.stage is not None else list(range(a.from_stage,8));records=[]
    def run(stage,label,command):
        with (out/f'phase{stage}_{label}.log').open('w') as log:
            result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,env=env)
        return {'phase':stage,'status':'PASSED' if result.returncode==0 else 'FAILED','exit_code':result.returncode,'action':label}
    for stage in stages:
        if stage==0:
            if a.profile=='smoke':
                cmd=[sys.executable,'scripts/upstream_benchmark.py','--problem','panda__1cube','--seed',str(a.seed),'--budget',str(a.budget),'--output-root',str(out/'upstream_smoke')]
            else:cmd=[sys.executable,'scripts/benchmark_upstream_suite.py','--seeds','10' if a.profile=='full' else '3','--budget',str(a.budget)]+(['--resume'] if a.resume else [])
            record=run(stage,'upstream_benchmark',cmd)
            record['meaning']='execution completed; inspect individual results and upstream test failures'
        elif stage==1:
            cmd=[sys.executable,'-m','industrial_cppflow.cli','prepare_paths','--data-root',a.data_root,'--analysis-root',a.analysis_root,'--output-root',a.processed_root]+(['--resume'] if a.resume else [])
            record=run(stage,'preprocessing',cmd)
        elif stage in (2,3,4,5,6):
            cfg=read_json(a.robot_config)
            try:
                require_verified(cfg)
                manifest=read_json(Path(a.processed_root)/'manifest.json')
                tasks=[t for t in manifest['tasks'] if (not a.robot or t['robot_id']==a.robot) and (not a.window or t['task_id']==a.window)]
                for task in tasks:require_verified(cfg,task['tool'],task['wobj'])
                record={'phase':stage,'status':'NOT_RUN','reason':'calibration gate passed; task-specific domain, scene and collision acceptance must be reviewed before formal batch'}
            except CalibrationMissing as e:record={'phase':stage,'status':'BLOCKED','failure_reason':'calibration_missing','reason':str(e)}
            # Debug assets are intentionally run through separate explicit CLIs;
            # they never cause a formal phase to be marked PASSED.
        else:
            ledger=run(stage,'task_ledger',[sys.executable,'scripts/register_industrial_tasks.py','--processed-root',a.processed_root,'--robot-config',a.robot_config,'--resume'])
            record=run(stage,'aggregate',[sys.executable,'scripts/aggregate_results.py'])
            record['industrial_status']='BLOCKED';record['ledger']=ledger
        records.append(record);print(record,flush=True)
        write_json(out/'progress.json',{'stages':records,'formal_project_complete':False})

if __name__=='__main__':main()
