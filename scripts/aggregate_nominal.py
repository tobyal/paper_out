"""Aggregate every saved nominal run, retaining failures and scope boundaries."""
import argparse,csv
from pathlib import Path
from collections import defaultdict
from industrial_cppflow.io import read_json,write_json

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',default='results/industrial_nominal')
    p.add_argument('--output-root',default='results/aggregate/industrial_nominal_v2');a=p.parse_args()
    rows=[]
    for f in sorted(Path(a.root).rglob('metrics.json')):
        m=read_json(f)
        if m.get('scope')!='industrial_nominal':continue
        timing=read_json(f.parent/'timing.json') if (f.parent/'timing.json').exists() else {}
        rows.append(dict(run=str(f.parent),task_id=m['task_id'],method=m['method'],seed=m['seed'],status=m['status'],
            kinematic_success=m['success'],collision_validated=m['collision_validated'],lm_damping=m.get('lm_damping',1e-6),
            rail_mode=m.get('rail_mode','fixed_original' if m['method']=='B0_fixed' else 'free_7dof'),
            position_max_mm=m['pos_err_mm']['max'],rotation_max_deg=m['rot_err_deg']['max'],
            revolute_step_deg=m['mjac_revolute_deg'],rail_step_mm=m['mjac_prismatic_mm'],
            first_valid_seconds=m['first_valid_seconds'],total_seconds=timing.get('total'),failure_reason=m['failure_reason']))
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    if rows:
        with (out/'runs.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)
    counts=defaultdict(lambda:{'runs':0,'kinematic_successes':0})
    for r in rows:counts[r['method']]['runs']+=1;counts[r['method']]['kinematic_successes']+=int(r['kinematic_success'])
    write_json(out/'summary.json',{'scope':'Industrial Nominal Simulation, kinematics-only pilot',
        'selection':'All saved runs including repeated attempts; not an unbiased 162-task success rate',
        'run_count':len(rows),'methods':dict(counts),'collision_validated_runs':sum(r['collision_validated'] for r in rows),
        'verified_industrial_successes':0})
    print(dict(counts),flush=True)

if __name__=='__main__':main()
