"""Predeclared synthetic integration/ablation suite, separate from E2 industrial."""
import argparse,subprocess,sys
from pathlib import Path
from industrial_cppflow.io import write_json,read_json

def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint-root',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--seeds',type=int,default=3);p.add_argument('--budget',type=float,default=60);p.add_argument('--resume',action='store_true');a=p.parse_args()
    root=Path(a.output_root);root.mkdir(parents=True,exist_ok=True)
    methods=['B0_fixed','B1_numeric','B2_numeric_DP','B3_numeric_DP_LM','A_flow','B_flow_DP','C_flow_LM','CppFlow']
    jobs=[dict(task=f'fk_fixture_{i}',method=m,seed=s,status='NOT_RUN') for i in range(3) for s in range(a.seeds) for m in methods]
    write_json(root/'planned_runs.json',{'scope':'SYNTHETIC reconstruction-only; collision explicitly disabled',
        'jobs':jobs,'candidate_budget':175,'single_round':True,'formal_eligible':False})
    for job in jobs:
        dest=root/job['task']/job['method']/str(job['seed'])/'run001';dest.mkdir(parents=True,exist_ok=True)
        if (dest/'metrics.json').exists():
            if not a.resume:raise FileExistsError(dest)
        else:
            cmd=[sys.executable,'scripts/plan_cppflow.py','--urdf','assets/assumption_robot/robot.urdf',
                '--robot-config','configs/assumption/abb_reconstructed.json','--checkpoint-root',a.checkpoint_root,
                '--target-npz',f'data/debug_paths/{job["task"]}.npz','--output-root',str(dest),
                '--method',job['method'],'--seed',str(job['seed']),'--budget',str(a.budget),
                '--scene','kinematics_debug','--assumption-debug','--single-round']
            with (dest/'run.log').open('w') as f:
                try:res=subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,timeout=a.budget+120)
                except subprocess.TimeoutExpired:
                    write_json(dest/'metrics.json',{'status':'FAILED','success':False,'failure_reason':'process_timeout','industrial_success':False})
            if not (dest/'metrics.json').exists():write_json(dest/'metrics.json',{'status':'FAILED','success':False,'failure_reason':'process_failure','industrial_success':False})
        job['status']=read_json(dest/'metrics.json')['status'];print(job,flush=True)
        write_json(root/'suite_progress.json',{'planned':len(jobs),'finished':sum(j['status']!='NOT_RUN' for j in jobs),'jobs':jobs})

if __name__=='__main__':main()
