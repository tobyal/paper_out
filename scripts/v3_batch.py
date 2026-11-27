"""Frozen-code complete-cohort batch; all failures stay in the ledger."""
import argparse,os,subprocess,sys
from pathlib import Path
from industrial_cppflow.io import write_json,read_json,sha256

def main():
    p=argparse.ArgumentParser();p.add_argument('--code-root',required=True)
    p.add_argument('--checkpoint-root',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--targets-root',default='results/industrial_nominal/targets/tool_offset_0.59')
    p.add_argument('--robot',default='R12');p.add_argument('--seeds',type=int,nargs='+',default=[0])
    p.add_argument('--methods',nargs='+',default=['CppFlow']);p.add_argument('--budget',type=float,default=50)
    p.add_argument('--resume',action='store_true');a,extra=p.parse_known_args()
    prefix='*' if a.robot=='ALL' else a.robot
    tasks=sorted(Path(a.targets_root).glob(prefix+'_W*/target.npz'))
    if not tasks:raise ValueError('No task cohort')
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    source=Path(a.code_root).resolve();env=dict(os.environ,PYTHONPATH=str(source/'src'))
    identity=dict(vars(a),extra=extra,weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'),
        task_hashes={p.parent.name:sha256(p) for p in tasks},
        code_hashes={str(p.relative_to(source)):sha256(p) for folder in ['src','scripts'] for p in (source/folder).rglob('*.py')})
    identity.pop('resume')
    if (out/'manifest.json').exists() and read_json(out/'manifest.json')!=identity:raise ValueError('Batch identity mismatch')
    write_json(out/'manifest.json',identity);rows=[]
    for task in tasks:
        for method in a.methods:
            for seed in a.seeds:
                run=out/task.parent.name/method/f'seed{seed}'
                if not ((run/'metrics.json').exists() and a.resume):
                    run.mkdir(parents=True,exist_ok=True)
                    cmd=[sys.executable,str(source/'scripts/plan_cppflow.py'),'--urdf','assets/assumption_robot/robot.urdf',
                        '--robot-config','configs/assumption/abb_reconstructed.json','--target-npz',str(task),
                        '--scope','industrial_nominal','--scene','kinematics_debug','--method',method,
                        '--checkpoint-root',a.checkpoint_root,'--seed',str(seed),'--budget',str(a.budget),
                        '--lm-damping','0.001','--output-root',str(run),*extra]
                    with (run/'run.log').open('w') as log:code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
                    write_json(run/'execution.json',{'exit_code':code})
                m=read_json(run/'metrics.json') if (run/'metrics.json').exists() else {'success':False,'failure_reason':'no_result'}
                trace=read_json(run/'optimizer_trace.json') if (run/'optimizer_trace.json').exists() else []
                row={'task_id':task.parent.name,'method':method,'seed':seed,'success':m.get('success',False),
                    'failed_conditions':m.get('failed_conditions',[]),'failure_reason':m.get('failure_reason'),
                    'first_valid_seconds':m.get('first_valid_seconds'),
                    'position_max_mm':m.get('pos_err_mm',{}).get('max'),'rotation_max_deg':m.get('rot_err_deg',{}).get('max'),
                    'initial_seed':next((t for t in trace if t['stage']=='seed'),None)}
                rows.append(row);print(row,flush=True)
                write_json(out/'ledger.json',{'cohort':[p.parent.name for p in tasks],'planned_runs':len(tasks)*len(a.methods)*len(a.seeds),
                    'completed_runs':len(rows),'first_solution_mode':True,'runs':rows})

if __name__=='__main__':main()
