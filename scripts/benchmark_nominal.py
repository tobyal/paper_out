"""Fixed candidate-budget industrial nominal comparison, original paths intact."""
import argparse,subprocess,sys,os
from pathlib import Path
from industrial_cppflow.io import write_json,sha256,read_json

def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint-root',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--tasks',nargs='+',default=['R12_W001','R12_W009','R12_W016'])
    p.add_argument('--methods',nargs='+',default=['B0_fixed','B1_numeric','B2_numeric_DP','B3_numeric_DP_LM','A_flow','B_flow_DP','C_flow_LM','CppFlow'])
    p.add_argument('--seeds',type=int,nargs='+',default=[0,1,2]);p.add_argument('--lm-damping',type=float,default=.001)
    p.add_argument('--budget',type=float,default=60);p.add_argument('--resume',action='store_true');a=p.parse_args()
    root=Path(a.output_root);root.mkdir(parents=True,exist_ok=True);records=[]
    identity=dict(vars(a),weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'),k=175,single_round=True,
        selection='R12_W001 first R12 window; R12_W009 original priority/negative control; R12_W016 preidentified long window. Not a random population sample.')
    identity.pop('resume')
    if (root/'manifest.json').exists() and read_json(root/'manifest.json')!=identity:raise ValueError('Suite identity mismatch')
    write_json(root/'manifest.json',identity)
    for task in a.tasks:
        for method in a.methods:
            for seed in a.seeds:
                out=root/task/method/str(seed)/'run001';artifact=out/'metrics.json'
                if artifact.exists() and a.resume:
                    records.append({'task_id':task,'method':method,'seed':seed,'status':'REUSED'});continue
                out.mkdir(parents=True,exist_ok=True)
                cmd=[sys.executable,'scripts/plan_cppflow.py','--urdf','assets/assumption_robot/robot.urdf',
                    '--robot-config','configs/assumption/abb_reconstructed.json','--target-npz',f'results/industrial_nominal/targets/flange_proxy/{task}/target.npz',
                    '--scope','industrial_nominal','--scene','kinematics_debug','--checkpoint-root',a.checkpoint_root,
                    '--method',method,'--seed',str(seed),'--lm-damping',str(a.lm_damping),'--budget',str(a.budget),
                    '--single-round','--output-root',str(out)]
                with (out/'run.log').open('w') as log:done=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
                metric=read_json(artifact) if artifact.exists() else {}
                row={'task_id':task,'method':method,'seed':seed,'exit_code':done.returncode,'status':metric.get('status','ERROR'),'success':metric.get('success',False)}
                records.append(row);print(row,flush=True)
                write_json(root/'progress.json',{'executions':records,'planned_runs':len(a.tasks)*len(a.methods)*len(a.seeds)})

if __name__=='__main__':main()
