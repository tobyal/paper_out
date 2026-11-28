"""Paper tables and figures from actual V3/V4 records; private poses stay offline."""
import csv
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256


ROOT=Path('results/v4'); OUT=Path('results/aggregate/v4')


def csv_save(name,rows):
    if not rows:return
    fields=list(dict.fromkeys(key for row in rows for key in row))
    with (OUT/name).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');writer.writeheader();writer.writerows(rows)


def kinematic_rows(folder,generation,label):
    rows=[];folder=Path(folder)
    for file in sorted(folder.glob('*/CppFlow/seed*/metrics.json'))+sorted(folder.glob('*/B4_numeric_continuation/seed*/metrics.json')):
        m=read_json(file);c=read_json(file.parent/'config.json')
        rows.append(dict(generation=generation,cohort=folder.name,method=label,task_id=file.parents[2].name,seed=c['seed'],
            success=m['success'],first_valid_seconds=m.get('first_valid_seconds'),
            position_max_mm=m.get('pos_err_mm',{}).get('max'),rotation_max_deg=m.get('rot_err_deg',{}).get('max'),
            revolute_step_deg=m.get('mjac_revolute_deg'),rail_step_mm=m.get('mjac_prismatic_mm'),
            failed_conditions=';'.join(m.get('failed_conditions',[])),error=m.get('error','').strip().split('\n')[-1],
            target_sha256=c['target_sha256'],metrics_sha256=sha256(file)))
    return rows


def stats(rows,**labels):
    n=len(rows);times=np.array([r['first_valid_seconds'] if r['success'] and r.get('first_valid_seconds') is not None else np.inf for r in rows])
    result=dict(labels,attempts=n,unique_tasks=len({r['task_id'] for r in rows}),success=int(np.isfinite(times).sum()),
        success_only_median_seconds=float(np.median(times[np.isfinite(times)])) if np.isfinite(times).any() else None)
    for budget in [1,2.5,5,10,50]:result['solved_by_'+str(budget)+'s']=int((times<=budget).sum())
    return result


def collision_rows(folder,generation,method):
    rows=[];folder=Path(folder)
    if not (folder/'manifest.json').exists():return rows
    manifest=read_json(folder/'manifest.json')
    for file in sorted(folder.glob('R*_W*/mesh_*/metrics.json')):
        m=read_json(file);summary=read_json(file.parents[1]/'candidate_summary.json')
        rows.append(dict(generation=generation,cohort=folder.name,method=method,variant=file.parent.name,
            task_id=m['task_id'],seed=m['seed'],success=m['success'],first_valid_seconds=m.get('first_valid_seconds'),
            position_max_mm=m['pos_err_mm']['max'],rotation_max_deg=m['rot_err_deg']['max'],
            revolute_step_deg=m['mjac_revolute_deg'],rail_step_mm=m['mjac_prismatic_mm'],
            self_colliding_states=m['self_colliding_states'],environment_colliding_states=m['env_colliding_states'],
            samples=len(m['per_sample_pos_err_mm']),k=summary['k'],refine_steps=manifest['refine_steps'],
            eligible_nodes=summary['eligible_nodes'],timesteps_without_pose_candidate=summary['timesteps_without_pose_candidate'],
            timesteps_without_free_candidate=summary['timesteps_without_free_candidate'],
            pool_seconds=m['pool_seconds'],collision_candidate_seconds=m['candidate_collision_seconds'],
            online_seconds=m['measured_online_seconds'],metrics_sha256=sha256(file),path_sha256=sha256(file.parent/'path.npz')))
    return rows


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    kin=[];optimization=[];progress={}
    for name,label in [('flange','Flange LM'),('tcp','TCP LM'),('improved','TCP + bounded SO3 LM')]:
        folder=ROOT/('optimization_'+name);rows=kinematic_rows(folder,'V4.1',label);kin+=rows
        ledger=read_json(folder/'ledger.json') if (folder/'ledger.json').exists() else {}
        progress[folder.name]=dict(completed=ledger.get('completed_runs',0),planned=48)
        for seed in [1,3]:
            subset=[r for r in rows if r['seed']==seed]
            if subset:optimization.append(stats(subset,method=label,seed=seed,complete=len(subset)==24))
        if rows:optimization.append(stats(rows,method=label,seed='pooled_runs',complete=len(rows)==48))
    final=kinematic_rows(ROOT/'confirmation_all162','V4.1','Improved, corrected implementation');kin+=final
    progress['confirmation_all162']=dict(completed=len(final),planned=162)
    old_cpp=kinematic_rows('results/v3/fast_all162_cpp_seed1','V3 reused','CppFlow V3 frozen')
    old_num=kinematic_rows('results/v3/fast_all162_numeric_seed1','V3 reused','B4 numeric V3 frozen')
    assert len(old_cpp)==len(old_num)==162
    num_by_id={r['task_id']:r for r in old_num}
    paired=[]
    for row in old_cpp:
        other=num_by_id[row['task_id']];assert row['target_sha256']==other['target_sha256']
        if row['success'] and other['success']:
            paired.append(dict(task_id=row['task_id'],cppflow_seconds=row['first_valid_seconds'],numeric_seconds=other['first_valid_seconds'],
                cppflow_faster=row['first_valid_seconds']<other['first_valid_seconds']))
    efficiency=[stats(old_cpp,generation='V3 reused',method='CppFlow'),stats(old_num,generation='V3 reused',method='B4 numeric')]
    if final:efficiency.append(stats(final,generation='V4.1',method='Corrected improved',complete=len(final)==162))
    old_by_id={r['task_id']:r for r in old_cpp};repeat=[]
    for row in final:
        old=old_by_id[row['task_id']];assert old['target_sha256']==row['target_sha256']
        repeat.append(dict(task_id=row['task_id'],v3_success=old['success'],v4_success=row['success'],
            v3_first_valid_seconds=old['first_valid_seconds'],v4_first_valid_seconds=row['first_valid_seconds'],
            v3_error=old['error'],v4_error=row['error'],v4_failed_conditions=row['failed_conditions']))
    csv_save('version_confirmation.csv',repeat)
    csv_save('kinematic_tasks.csv',kin);csv_save('optimization_comparison.csv',optimization)
    csv_save('efficiency.csv',efficiency);csv_save('v3_paired_first_solution.csv',paired)
    collision=[]
    for folder,generation,method in [
        ('results/v3/r12_mesh_paired','V3 reused','Flow'),('results/v3/fast_r12_mesh_seed1','V3 reused','Flow'),
        (ROOT/'numeric_mesh_smoke','V4.1','NumericPose-DP'),(ROOT/'numeric_r12_remaining','V4.1','NumericPose-DP'),
        (ROOT/'cross_station_flow','V4.1','Flow'),(ROOT/'cross_station_numeric','V4.1','NumericPose-DP')]:
        collision+=collision_rows(folder,generation,method)
    groups={}
    for row in collision:
        group=(row['generation'],row['method'],row['task_id'].split('_')[0],row['variant'],row['seed'])
        groups.setdefault(group,[]).append(row)
    collision_summary=[]
    for (generation,method,robot,variant,seed),rows in groups.items():
        assert len({r['task_id'] for r in rows})==len(rows)
        collision_summary.append(dict(generation=generation,method=method,robot=robot,variant=variant,seed=seed,
            attempted=len(rows),success=sum(r['success'] for r in rows),
            outputs_with_self_collision=sum(r['self_colliding_states']>0 for r in rows),
            outputs_with_environment_collision=sum(r['environment_colliding_states']>0 for r in rows),
            tasks_without_free_candidate=sum(r['timesteps_without_free_candidate']>0 for r in rows)))
    csv_save('collision_tasks.csv',collision);csv_save('collision_comparison.csv',collision_summary)
    write_json(OUT/'summary.json',dict(progress=progress,optimization=optimization,efficiency=efficiency,
        v3_shared_successes=len(paired),v3_cppflow_faster=sum(r['cppflow_faster'] for r in paired),collision=collision_summary,
        timing='shared A6000; V3 reused records and V4 new records separate; successful-time median is conditional; mesh_off stop time is kinematic, not collision-confirmed',
        scope='Industrial Nominal Simulation; original main chain and three vehicle meshes; no installed-tool/rail/auxiliary collision, dynamics or continuous-sweep certificate'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    lookup={(r['generation'],r['method'],r['robot'],r['variant'],r['seed']):r for r in collision_summary}
    if all(('V4.1','NumericPose-DP',robot,'mesh_on',1) in lookup and lookup[('V4.1','NumericPose-DP',robot,'mesh_on',1)]['attempted']==n for robot,n in [('R12',24),('R11',3),('R21',3),('R22',3)]):
        robots=['R12','R11','R21','R22'];fig,ax=plt.subplots(figsize=(9,4.4));x=np.arange(4)
        for i,(method,variant,label) in enumerate([('Flow','mesh_off','Flow, post-check'),('Flow','mesh_on','Flow, mesh feedback'),('NumericPose-DP','mesh_on','Numerical + mesh')]):
            selected=[lookup[('V3 reused' if robot=='R12' and method=='Flow' else 'V4.1',method,robot,variant,1)] for robot in robots]
            bars=ax.bar(x+(i-1)*.24,[100*r['success']/r['attempted'] for r in selected],width=.24,label=label)
            for bar,r in zip(bars,selected):ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()+1,f'{r["success"]}/{r["attempted"]}',ha='center',fontsize=8)
        ax.set_xticks(x,['R12 full cohort','R11 length cases','R21 length cases','R22 length cases']);ax.set(ylabel='Valid paths (%)',ylim=(0,115))
        handles,labels=ax.get_legend_handles_labels();fig.legend(handles,labels,ncol=3,loc='upper center',bbox_to_anchor=(.5,.92),fontsize=8)
        fig.suptitle('Source-mesh feasibility, seed 1; R12 learned results reused from V3')
        fig.tight_layout(rect=[0,0,1,.83]);fig.savefig(OUT/'collision_comparison.png',dpi=200);fig.savefig(OUT/'collision_comparison.pdf');plt.close(fig)
    fig,axes=plt.subplots(1,2,figsize=(10,3.7))
    for label,records,color in [('CppFlow',old_cpp,'#1565c0'),('Numeric continuation',old_num,'#ef6c00')]:
        times=np.array([r['first_valid_seconds'] if r['success'] else np.inf for r in records]);x=np.r_[0,np.sort(times[np.isfinite(times)]),50]
        y=np.array([(times<=t).mean()*100 for t in x])
        for ax in axes:ax.step(x,y,where='post',label=label,color=color)
    axes[0].set(xlim=(0,5),ylim=(0,102),xlabel='Online time (s)',ylabel='Solved / all 162 paths (%)',title='Short compute budget')
    axes[1].set(xlim=(0,50),ylim=(0,102),xlabel='Online time (s)',title='Full 50 s budget')
    axes[1].legend(loc='lower right');fig.suptitle('V3 frozen evidence reused; shared A6000; kinematics only')
    fig.tight_layout();fig.savefig(OUT/'time_budget.png',dpi=200);fig.savefig(OUT/'time_budget.pdf');plt.close(fig)
    if all(progress['optimization_'+n]['completed']==48 for n in ['flange','tcp','improved']):
        starts=[]
        for task in sorted({r['task_id'] for r in kin if r['cohort']=='optimization_flange'}):
            for seed in [1,3]:
                observed=[]
                for name in ['flange','tcp','improved']:
                    trace=read_json(ROOT/('optimization_'+name)/task/'CppFlow'/('seed'+str(seed))/'optimizer_trace.json')
                    observed.append({k:v for k,v in trace[0].items() if k!='seconds'})
                starts.append(dict(task_id=task,seed=seed,initial_seed_metrics_equal=observed[0]==observed[1]==observed[2]))
        write_json(OUT/'optimization_initialization_check.json',dict(runs=len(starts),
            all_initial_seed_metrics_equal=all(r['initial_seed_metrics_equal'] for r in starts),results=starts,
            interpretation='Same weights, task and RNG seed; equality checks first DP seed scalar metrics, not a separate full-candidate array comparison'))
        labels=['Flange LM','TCP LM','TCP + bounded SO3 LM'];x=np.arange(3);fig,ax=plt.subplots(figsize=(8,4.5))
        for i,budget in enumerate([1,2.5,5,50]):
            vals=[next(r for r in optimization if r['method']==m and r['seed']=='pooled_runs')['solved_by_'+str(budget)+'s'] for m in labels]
            ax.bar(x+(i-1.5)*.18,vals,width=.18,label=str(budget)+' s')
        ax.set(ylim=(0,51),ylabel='Solved runs / 48');fig.suptitle('R12 optimization comparison: 24 paths x seeds 1, 3')
        ax.set_xticks(x,labels);handles,legend_labels=ax.get_legend_handles_labels()
        fig.legend(handles,legend_labels,ncol=4,loc='upper center',bbox_to_anchor=(.5,.93));fig.tight_layout(rect=[0,0,1,.83])
        fig.savefig(OUT/'optimization_budget.png',dpi=200);fig.savefig(OUT/'optimization_budget.pdf');plt.close(fig)
        traces=[];fig,axes=plt.subplots(1,2,figsize=(10,3.8))
        for name,label in zip(['flange','tcp','improved'],labels):
            file=ROOT/('optimization_'+name)/'R12_W004/CppFlow/seed1/optimizer_trace.json'
            trace=read_json(file)
            for r in trace:traces.append(dict(method=label,**r))
            axes[0].semilogy([r['seconds'] for r in trace],[max(r['position_max_mm'],1e-6) for r in trace],label=label)
            axes[1].semilogy([r['seconds'] for r in trace],[max(r['mjac_revolute_deg']/7,r['mjac_prismatic_mm']/20,1e-6) for r in trace],label=label)
        axes[0].axhline(.1,color='k',ls=':',label='Acceptance threshold');axes[1].axhline(1,color='k',ls=':')
        axes[0].set(xlabel='Online time (s)',ylabel='Maximum TCP position error (mm)')
        axes[1].set(xlabel='Online time (s)',ylabel='Maximum normalized adjacent change')
        axes[0].legend(fontsize=7);fig.suptitle('R12 W004, seed 1: illustrative optimization trace')
        fig.tight_layout();fig.savefig(OUT/'optimization_trace.png',dpi=200);fig.savefig(OUT/'optimization_trace.pdf');plt.close(fig)
        csv_save('W004_optimization_trace.csv',traces)
    print(dict(progress=progress,optimization=optimization,collision=collision_summary),flush=True)


if __name__=='__main__':main()
