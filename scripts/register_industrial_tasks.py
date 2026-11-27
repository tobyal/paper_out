"""Create the complete planned-run ledger, preserving every blocked industrial task."""
import argparse,csv
from pathlib import Path
from industrial_cppflow.io import read_json,write_json,sha256
from industrial_cppflow.robot import require_verified,CalibrationMissing

METHODS=['B0_fixed','B1_numeric','B2_numeric_DP','B3_numeric_DP_LM','CppFlow','A_flow','B_flow_DP','C_flow_LM']

def main():
    p=argparse.ArgumentParser();p.add_argument('--processed-root',default='data/processed');p.add_argument('--robot-config',default='configs/verified/abb.json')
    p.add_argument('--output-root',default='results/industrial');p.add_argument('--seeds',type=int,default=10);p.add_argument('--resume',action='store_true');a=p.parse_args()
    cfg=read_json(a.robot_config);manifest=read_json(Path(a.processed_root)/'manifest.json');out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    identity={'data_sha256':sha256(Path(a.processed_root)/'manifest.json'),'config_sha256':sha256(a.robot_config),'seeds':a.seeds}
    if (out/'manifest.json').exists():
        if not a.resume or read_json(out/'manifest.json')['identity']!=identity:raise FileExistsError('Use new ledger directory for changed inputs')
        return
    tasks=[];runs=[]
    for task in manifest['tasks']:
        try:require_verified(cfg,task['tool'],task['wobj']);status='NOT_RUN';reason='ready_pending_execution'
        except CalibrationMissing as e:status='BLOCKED';reason=str(e)
        row={k:task[k] for k in ('task_id','robot_id','tool','wobj','sample_count','observed_external_axis_m')}
        row.update(status=status,reason=reason,source_sha256=task['source_sha256'],formal_success=False)
        tasks.append(row)
        for scene in ('self_only','vehicle_env'):
            for method in METHODS:
                for seed in range(a.seeds):
                    runs.append(dict(row,scene=scene,method=method,mode='fixed_original' if method=='B0_fixed' else 'free_7dof',seed=seed,
                        budget_s=60,position_mm=.1,rotation_deg=.1,revolute_step_deg=7,prismatic_step_mm=20,K=175))
    for filename,rows in [('task_status.csv',tasks),('planned_runs.csv',runs)]:
        with (out/filename).open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    write_json(out/'excluded_windows.json',manifest['excluded'])
    write_json(out/'manifest.json',{'status':'BLOCKED' if any(t['status']=='BLOCKED' for t in tasks) else 'NOT_RUN',
        'identity':identity,'regular_tasks':len(tasks),'excluded_tasks':len(manifest['excluded']),'planned_runs':len(runs),
        'blocked_tasks':sum(t['status']=='BLOCKED' for t in tasks),'attempted_industrial_plans':0,
        'pilot':['R12_W009','R12_W014','R12_W016'],'order':'pilot -> R12 same-tool 15 -> R12 all24 -> all162',
        'STAMPEDE_TORM':'NOT_REPRODUCED; no custom baseline is named STAMPEDE/TORM'})
    print('Registered',len(tasks),'tasks and',len(runs),'planned runs; blocked',sum(t['status']=='BLOCKED' for t in tasks))

if __name__=='__main__':main()
