"""Aggregate actual run artifacts; blocked industrial ledger is separate."""
import argparse,csv,collections
import re
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json

def csv_write(path,rows):
    fields=sorted(set().union(*(r.keys() for r in rows))) if rows else ['status']
    with Path(path).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)

def main():
    p=argparse.ArgumentParser();p.add_argument('--results-root',default='results');p.add_argument('--output-root',default='results/aggregate');a=p.parse_args()
    root=Path(a.results_root);out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True);rows=[]
    for file in sorted(root.rglob('metrics.json')):
        if out in file.parents:continue
        m=read_json(file)
        if 'results' in m:continue # E1 has candidate-level table, not path runs.
        exp=file.relative_to(root).parts[0];tfile=file.parent/'timing.json';timing=read_json(tfile) if tfile.exists() else {}
        config=read_json(file.parent/'config.json') if (file.parent/'config.json').exists() else {}
        variant=('legacy_rot_yz' if '__rot_yz/' in file.as_posix() else 'official_standard') if exp=='E0' else ('ablation_100k' if 'ablation_100k' in file.parts else 'ablation_10k' if 'ablation_10k' in file.parts else 'initial_debug')
        siblings=sorted(p.name for p in file.parent.parent.glob('run*') if re.fullmatch(r'run\d+',p.name) and (p/'metrics.json').exists())
        selected=(file.parent.name==siblings[-1]) if re.fullmatch(r'run\d+',file.parent.name) and siblings else True
        row={'path':str(file),'experiment':exp,'variant':variant,'selected_latest':selected,'status':m['status'],'success':bool(m.get('success',False)),
             'method':m.get('method',config.get('method','CppFlow')),'seed':m.get('seed',config.get('seed')),
             'scope':m.get('scope','official upstream' if exp=='E0' else 'debug'),
             'robot':config.get('robot', 'ABB_reconstructed' if exp=='E_debug' else config.get('problem','unknown').split('__')[0]),
             'industrial_success':False,'first_valid_seconds':m.get('first_valid_seconds',timing.get('first_valid_seconds')),
             'total_seconds':timing.get('total',timing.get('planning_wall_seconds')),
             'position_max_mm':m.get('pos_err_mm',{}).get('max'),'rotation_max_deg':m.get('rot_err_deg',{}).get('max'),
             'mjac_revolute_deg':m.get('mjac_revolute_deg'),'mjac_prismatic_mm':m.get('mjac_prismatic_mm'),
             'failure_reason':m.get('failure_reason')}
        rows.append(row)
    csv_write(out/'runs.csv',rows)
    def grouped(keys):
        groups=collections.defaultdict(list)
        for row in rows:
            if row['selected_latest']:groups[tuple(row.get(k) for k in keys)].append(row)
        result=[]
        for group,items in groups.items():
            successes=sum(r['success'] for r in items);times=[r['first_valid_seconds'] for r in items if r['first_valid_seconds'] is not None]
            result.append(dict(zip(keys,group),runs=len(items),passed=successes,failed=len(items)-successes,
                success_rate=successes/len(items),success_2_5s=sum(t<=2.5 for t in times)/len(items),
                success_50s=sum(t<=50 for t in times)/len(items),
                first_valid_median_success_only_s=float(np.median(times)) if times else None,
                time_failure_handling='right censored; excluded only from explicitly success-only median',industrial_success=False))
        return result
    csv_write(out/'summary_by_method.csv',grouped(['experiment','variant','method','scope']))
    csv_write(out/'summary_by_robot.csv',grouped(['experiment','robot']))
    csv_write(out/'ablation.csv',[r for r in grouped(['experiment','variant','method','scope']) if r['experiment']=='E_debug'])
    validations=[]
    for file in root.rglob('validation.json'):
        m=read_json(file);validations.append({'path':str(file),'status':m.get('status'),'scope':m.get('scope'),
            'samples':m.get('sample_count'),'position_max_mm':m.get('max_position_mm'),'rotation_max_deg':m.get('max_rotation_deg'),
            'industrial_success':m.get('industrial_success',False),'collision_validation':m.get('collision_validation'),
            'convex_overlap_states':m.get('convex_overlap_states'),'dense_target_pose_status':m.get('dense_target_pose_status')})
    csv_write(out/'validation.csv',validations)
    ledger=read_json(root/'industrial/manifest.json') if (root/'industrial/manifest.json').exists() else {}
    coverage=[{'scope':'formal industrial','planned_tasks':ledger.get('regular_tasks',162),'attempted_tasks':ledger.get('attempted_industrial_plans',0),
               'blocked_tasks':ledger.get('blocked_tasks'),'excluded_tasks':ledger.get('excluded_tasks'),'success_count':0}]
    csv_write(out/'coverage.csv',coverage)
    # Actual data figures only. Separate diagnostic experiments from official E0.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for exp in ('E0','E_debug'):
        subset=[r for r in grouped(['experiment','variant','method','scope']) if r['experiment']==exp]
        if not subset:continue
        fig,ax=plt.subplots(figsize=(12,5));labels=[r['method']+' / '+r['variant'] for r in subset]
        ax.bar(labels,[100*r['success_rate'] for r in subset]);ax.set_ylim(0,100);ax.set_ylabel('Valid path rate (%)')
        ax.set_title('Official upstream reproduction' if exp=='E0' else 'Synthetic kinematics only — NOT industrial validation')
        ax.tick_params(axis='x',rotation=25);fig.tight_layout()
        for ext in ('png','pdf'):fig.savefig(out/(exp+'_success.'+ext),dpi=180)
        plt.close(fig)
    write_json(out/'manifest.json',{'run_records':len(rows),'validation_records':len(validations),
        'formal_industrial_success_count':0,'selection':'all saved actual run records; historical reruns included and identified by full path',
        'summary_selection':'latest run ID per same experiment/task/method/seed; all earlier records retained in runs.csv',
        'publication_status':'preliminary diagnostic tables; timing contention and historical code revisions prohibit paper claims'})
    print('Aggregated',len(rows),'real run records')

if __name__=='__main__':main()
