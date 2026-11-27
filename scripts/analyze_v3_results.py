"""Derived confirmation tables and paired target statistics; no private poses."""
import csv, collections
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256


def export_csv(path, rows):
    if not rows:return
    fields=sorted(set().union(*(r.keys() for r in rows)))
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');writer.writeheader();writer.writerows(rows)


def main():
    root=Path('results/v3');out=Path('results/aggregate/v3');out.mkdir(parents=True,exist_ok=True)
    synthetic=[];paired=[];control={};target_hash=None
    models=['v2_20k','fk_weak_bounds','fk_strong_bounds','nll_reset10k','nll_extended100k']
    for name in models:
        base=root/'fresh_evaluation_fast'/name
        if not (base/'metrics.json').exists():continue
        config=read_json(base/'config.json')
        if target_hash is None:target_hash=config['dataset_sha256']
        assert config['dataset_sha256']==target_hash
        for row in read_json(base/'metrics.json')['results']:
            k=row['K'];method=row['method'];n=row['targets'];p=row['target_success_count']/n
            z=1.959963984540054;denom=1+z*z/n;center=(p+z*z/(2*n))/denom
            radius=z*np.sqrt(p*(1-p)/n+z*z/(4*n*n))/denom
            synthetic.append(dict(model=name,**row,weights_sha256=config['weights_sha256'],
                coverage_wilson95_low=center-radius,coverage_wilson95_high=center+radius))
            with np.load(base/f'{method}_K{k}.npz') as data:
                passed=data['valid'].reshape(-1,k).any(1)
                target=data['target'].copy()
            key=(method,k)
            if name=='v2_20k':control[key]=(passed,target)
            if method!='IKFlow_pose_LM':continue
            for reference in [('uniform_pose_LM',k),('IKFlow_pose_LM',k)]:
                # Uniform rows occur after flow rows; load its same-target artifact.
                if reference not in control:
                    with np.load(root/'fresh_evaluation_fast/v2_20k'/f'{reference[0]}_K{k}.npz') as data:
                        control[reference]=(data['valid'].reshape(-1,k).any(1),data['target'].copy())
                baseline,baseline_target=control[reference];assert np.array_equal(target,baseline_target)
                delta=passed.astype(int)-baseline.astype(int)
                probs=np.array([(delta==-1).mean(),(delta==0).mean(),(delta==1).mean()])
                draws=np.random.default_rng(5107).multinomial(n,probs,size=10000)
                ci=np.quantile((draws[:,2]-draws[:,0])/n,[.025,.975])
                paired.append(dict(model=name,K=k,reference='v2_20k/'+reference[0],
                    both_pass=int((passed&baseline).sum()),only_model=int((passed&~baseline).sum()),
                    only_reference=int((~passed&baseline).sum()),both_fail=int((~passed&~baseline).sum()),
                    coverage_difference=float(delta.mean()),bootstrap95_low=float(ci[0]),bootstrap95_high=float(ci[1])))
    export_csv(out/'fresh_models.csv',synthetic);export_csv(out/'fresh_paired_targets.csv',paired)
    write_json(out/'fresh_evaluation_summary.json',dict(models_complete=sorted(set(r['model'] for r in synthetic)),
        dataset_sha256=target_hash,expected_models=models,results=synthetic,paired_targets=paired,
        uncertainty_scope='IID sampled FK targets for fixed trained weights and candidate realization; not industrial paths or training-seed uncertainty',
        controls='one identity-verified uniform control, reused across models; not five replicates'))

    # Complete cohorts only for paired final comparisons; partial ledgers retained elsewhere.
    complete={};failures=[]
    for directory in sorted(root.glob('fast_*')):
        ledger=directory/'ledger.json'
        if not ledger.exists():continue
        data=read_json(ledger)
        if data['completed_runs']!=data['planned_runs']:continue
        complete[directory.name]=data['runs']
        for row in data['runs']:
            if row['success']:continue
            method=row.get('method',row.get('variant'))
            run=directory/row['task_id']/(method if 'variant' in row else f'{method}/seed{row["seed"]}')
            metric=read_json(run/'metrics.json')
            trace=read_json(run/'optimizer_trace.json') if (run/'optimizer_trace.json').exists() else []
            continuation=read_json(run/'continuation.json') if (run/'continuation.json').exists() else {}
            pose_met=[x for x in trace if x.get('position_max_mm',float('inf'))<=.1 and x.get('rotation_max_deg',float('inf'))<=.1]
            continuous=[x for x in trace if x.get('mjac_revolute_deg',float('inf'))<=7 and x.get('mjac_prismatic_mm',float('inf'))<=20]
            failures.append(dict(cohort=directory.name,task_id=row['task_id'],method=method,
                failed_conditions=';'.join(metric.get('failed_conditions',[])),
                error=metric.get('error','').strip().split('\n')[-1] or None,trace_count=len(trace),pose_feasible_iterates=len(pose_met),
                continuous_iterates=len(continuous),any_jointly_valid_iterate=any(x.get('success',False) for x in trace),
                completed_waypoints=continuation.get('completed_waypoints'),total_waypoints=continuation.get('total_waypoints'),
                surviving_chains=continuation.get('surviving_chains'),metrics_sha256=sha256(run/'metrics.json')))
    export_csv(out/'confirmation_failures.csv',failures)
    industrial_candidates=[];industrial_summary=[]
    for name in models:
        file=root/'industrial_candidate_audit'/name/'metrics.json'
        if not file.exists():continue
        records=read_json(file)['results'];assert len(records)==24
        industrial_candidates.extend(dict(model=name,**row) for row in records)
        total=sum(r['candidates'] for r in records)
        industrial_summary.append(dict(model=name,candidates=total,
            rail_outside_fraction=sum(r['rail_outside_count'] for r in records)/total,
            in_domain_fraction=sum(r['in_domain_candidates'] for r in records)/total,
            tasks_with_no_domain_candidate_at_some_waypoint=sum(r['timesteps_without_in_domain_candidates']>0 for r in records),
            raw_tcp_position_mean_mm=sum(r['raw_tcp_position_mean_mm']*r['candidates'] for r in records)/total,
            clamped_tcp_position_mean_mm=sum(r['clamped_tcp_position_mean_mm']*r['candidates'] for r in records)/total,
            raw_rotation_mean_deg=sum(r['raw_rotation_mean_deg']*r['candidates'] for r in records)/total))
    export_csv(out/'industrial_candidate_audit.csv',industrial_candidates)
    write_json(out/'industrial_candidate_summary.json',dict(models=industrial_summary,
        scope='All R12 first-round candidates; same official per-path correlated latent samples; no retraining on these diagnostics'))
    single=root/'fast_r12_damping1e3_seed2/R12_W007/CppFlow/seed2'
    multi=root/'failure_followup/R12_W007_multiround'
    if (multi/'metrics.json').exists():
        a=read_json(single/'config.json');b=read_json(multi/'config.json')
        for key in ['target_sha256','weights_sha256','source_sha256','method','seed','k','budget','lm_damping','tcp_residual','stable_pose']:
            assert a[key]==b[key],key
        first_a=read_json(single/'optimizer_trace.json')[0];first_b=read_json(multi/'optimizer_trace.json')[0]
        assert {k:v for k,v in first_a.items() if k!='seconds'}=={k:v for k,v in first_b.items() if k!='seconds'}
        am=read_json(single/'metrics.json');bm=read_json(multi/'metrics.json');rounds=read_json(multi/'rounds.json')
        write_json(out/'W007_candidate_followup.json',dict(task_id='R12_W007',seed=2,
            single_round_success=am['success'],multi_round_success=bm['success'],
            first_valid_seconds=bm['first_valid_seconds'],candidate_rounds=rounds,
            first_seed_metrics_identical_except_timing=True,acceptance_thresholds=bm['thresholds'],
            source_sha256=a['source_sha256'],single_metrics_sha256=sha256(single/'metrics.json'),
            multi_metrics_sha256=sha256(multi/'metrics.json'),
            interpretation='Additional candidates changed the graph initialization and led to a valid LM solution; this single follow-up does not prove absence of feasible solutions in the original candidate basin.'))
    short=[]
    for task in ['R11_W020','R21_W055']:
        old=root/'fast_all162_cpp_seed1'/task/'CppFlow/seed1';new=root/'short_path_followup'/task
        if not (new/'metrics.json').exists():continue
        a=read_json(old/'config.json');b=read_json(new/'config.json')
        for key in ['target_sha256','weights_sha256','method','seed','k','budget','lm_damping','tcp_residual','stable_pose']:
            assert a[key]==b[key],key
        before=read_json(old/'metrics.json');after=read_json(new/'metrics.json')
        short.append(dict(task_id=task,original_error=before.get('error','').strip().split('\n')[-1],
            original_success=before['success'],followup_success=after['success'],first_valid_seconds=after.get('first_valid_seconds'),
            position_max_mm=after.get('pos_err_mm',{}).get('max'),rotation_max_deg=after.get('rot_err_deg',{}).get('max'),
            followup_metrics_sha256=sha256(new/'metrics.json'),original_metrics_sha256=sha256(old/'metrics.json'),
            original_adapter_sha256=sha256(old/'implementation/upstream_adapter.py'),followup_adapter_sha256=sha256(new/'implementation/upstream_adapter.py')))
    write_json(out/'short_path_followup.json',dict(results=short,scope='Separate corrected-code follow-ups; not backfilled into the frozen 162-path success rate'))
    cmp=[];first=complete.get('fast_all162_cpp_seed1');second=complete.get('fast_all162_numeric_seed1')
    if first is not None and second is not None:
        aa={x['task_id']:x for x in first};bb={x['task_id']:x for x in second};assert aa.keys()==bb.keys() and len(aa)==162
        for group in ['ALL','R11','R12','R21','R22']:
            keys=[k for k in aa if group=='ALL' or k.startswith(group+'_')]
            a=np.array([aa[k]['success'] for k in keys]);b=np.array([bb[k]['success'] for k in keys])
            cmp.append(dict(robot=group,n=len(keys),cppflow_success=int(a.sum()),numeric_success=int(b.sum()),
                both_success=int((a&b).sum()),cppflow_only=int((a&~b).sum()),numeric_only=int((~a&b).sum()),both_fail=int((~a&~b).sum())))
    write_json(out/'confirmation_summary.json',dict(complete_cohorts=list(complete),all162_comparison=cmp,
        industrial_path_inference='Descriptive complete-cohort counts; paths are correlated, no IID significance claim',failures=failures))

    training=[];curves={}
    directories={
        'v2_20k':'abb_v2_capacity12_100k_seed0',
        'fk_weak_bounds':'abb_v3_fk_consistency_10k_seed71',
        'fk_strong_bounds':'abb_v3_fk_bounds100_10k_seed71',
        'nll_reset10k':'abb_v3_nll_reset10k_seed71',
        'nll_extended100k':'abb_v3_capacity12_100k_steps100k_seed0'}
    for name,directory in directories.items():
        folder=Path('checkpoints')/directory
        if not (folder/'status.json').exists():continue
        status=read_json(folder/'status.json')
        with (folder/'loss.csv').open() as f:loss=list(csv.DictReader(f))
        curves[name]=loss;export_csv(out/(name+'_training.csv'),loss)
        objective='validation_objective' if 'validation_objective' in loss[0] else 'validation_nll'
        selected=min(loss,key=lambda row:float(row[objective]))
        manifest=read_json(folder/'weights_manifest.json')
        training.append(dict(model=name,status=status['status'],executed_steps=status['step'],
            steps_are='additional from V2' if 'validation_objective' in loss[0] else 'total',
            validation_selected_step=int(selected['step']),validation_selection_objective=objective,
            best_validation_objective=float(selected[objective]),last_validation_objective=float(loss[-1][objective]),
            elapsed_seconds=float(loss[-1]['elapsed_s']),weights_sha256=manifest['weights_sha256'],
            loss_csv_sha256=sha256(folder/'loss.csv'),
            training_source_sha256=sha256(folder/'implementation.py') if (folder/'implementation.py').exists() else None))
    write_json(out/'training_summary.json',dict(models=training,
        caveat='NLL validation contains SoftFlow noise; selected-weight step and completed training step are reported separately. Fresh confirmation targets never used for selection.'))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    colors=dict(zip(models,plt.rcParams['axes.prop_cycle'].by_key()['color']))
    ablation=complete.get('fast_r12_ablation_corrected_seed2')
    if ablation:
        from matplotlib.colors import ListedColormap
        tasks=sorted(set(r['task_id'] for r in ablation));methods=['A_flow','B_flow_DP','C_flow_LM','CppFlow']
        lookup={(r['task_id'],r['method']):r['success'] for r in ablation}
        values=np.array([[lookup[(t,m)] for m in methods] for t in tasks])
        fig,ax=plt.subplots(figsize=(6,7));ax.imshow(values,aspect='auto',interpolation='nearest',cmap=ListedColormap(['#eceff1','#1565c0']),vmin=0,vmax=1)
        ax.set_xticks(range(4),[name+'\n'+str(values[:,i].sum())+'/'+str(len(tasks)) for i,name in enumerate(['Flow','Flow + DP','Flow + LM','Full'])])
        ax.set_yticks(range(24),tasks);ax.tick_params(axis='y',labelsize=8)
        ax.set_title('R12 single-round ablation, seed 2, K175\nBlue: passed; gray: failed (unchanged constraints)')
        fig.tight_layout();fig.savefig(out/'module_ablation.png',dpi=180);fig.savefig(out/'module_ablation.pdf');plt.close(fig)
    model_runs={name:complete.get('fast_r12_model_'+name) for name in models}
    if all(model_runs.values()) and len(set(r['model'] for r in synthetic))==len(models):
        labels=['V2 20k','FK bound 1','FK bound 100','NLL reset +10k','NLL 100k']
        fig,axes=plt.subplots(1,2,figsize=(11,4));x=np.arange(len(models))
        for k,offset in [(1,-.18),(175,.18)]:
            values=[next(r['target_success_rate'] for r in synthetic if r['model']==name and r['method']=='IKFlow_pose_LM' and r['K']==k)*100 for name in models]
            axes[0].bar(x+offset,values,width=.36,label='K='+str(k))
        values=[sum(r['success'] for r in model_runs[name]) for name in models]
        axes[1].bar(x,values,color=[colors[name] for name in models])
        for i,v in enumerate(values):axes[1].text(i,v+.3,f'{v}/24',ha='center',fontsize=8)
        for ax in axes:ax.set_xticks(x,labels,rotation=25,ha='right')
        axes[0].set(ylabel='Fresh FK target coverage after 15 LM (%)',ylim=(0,105));axes[0].legend(loc='upper center',bbox_to_anchor=(.5,1.16),ncol=2)
        axes[1].set(ylabel='Complete R12 paths solved',ylim=(0,26))
        fig.tight_layout();fig.savefig(out/'model_transfer.png',dpi=180);fig.savefig(out/'model_transfer.pdf');plt.close(fig)
    if cmp:
        fig,axes=plt.subplots(1,2,figsize=(11,4.5))
        per_robot=cmp[1:];x=np.arange(len(per_robot))
        axes[0].bar(x-.18,[100*r['cppflow_success']/r['n'] for r in per_robot],width=.36,label='CppFlow adapted')
        axes[0].bar(x+.18,[100*r['numeric_success']/r['n'] for r in per_robot],width=.36,label='Numeric continuation')
        axes[0].set_xticks(x,[r['robot']+' (n='+str(r['n'])+')' for r in per_robot]);axes[0].set(ylabel='Path success (%)',ylim=(0,105))
        for label,records in [('CppFlow adapted',first),('Numeric continuation',second)]:
            times=np.array([r['first_valid_seconds'] if r['success'] else np.inf for r in records])
            grid=np.r_[0,np.geomspace(.01,50,200)]
            axes[1].plot(grid,[(times<=t).mean()*100 for t in grid],label=label)
        axes[1].set(xlabel='Measured online time (s)',ylabel='Solved / all 162 paths (%)',xlim=(0,50),ylim=(0,105))
        handles,labels=axes[0].get_legend_handles_labels()
        fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.5,.94),ncol=2,fontsize=9)
        fig.suptitle('Frozen seed 1, same A6000 shared server; kinematics only')
        fig.tight_layout(rect=[0,0,1,.86]);fig.savefig(out/'all162_confirmation.png',dpi=180);fig.savefig(out/'all162_confirmation.pdf');plt.close(fig)
    if curves:
        fig,axes=plt.subplots(1,2,figsize=(11,4))
        for name,loss in curves.items():
            additional='validation_objective' in loss[0]
            steps=[int(r['step'])+(20000 if additional else 0) for r in loss]
            axes[0].plot(steps,[float(r['validation_nll']) for r in loss],label=name,linewidth=.8,color=colors[name])
            if additional:axes[1].plot(steps,[float(r['raw_val_rotation_deg']) for r in loss],label=name,linewidth=.9,color=colors[name])
        axes[0].set(xlabel='Total training updates',ylabel='Validation NLL')
        axes[1].set(xlabel='Total training updates',ylabel='Raw validation mean rotation error (deg)')
        axes[0].legend(fontsize=7);axes[1].legend(fontsize=7);fig.tight_layout()
        fig.savefig(out/'training_curves.png',dpi=180);fig.savefig(out/'training_curves.pdf');plt.close(fig)
    if synthetic:
        fig,axes=plt.subplots(1,2,figsize=(11,4))
        for name in models:
            values=sorted([r for r in synthetic if r['model']==name and r['method']=='IKFlow_pose_LM'],key=lambda r:r['K'])
            if not values:continue
            axes[0].plot([r['K'] for r in values],[100*r['target_success_rate'] for r in values],'-o',label=name,color=colors[name])
            raw=next(r for r in synthetic if r['model']==name and r['method']=='IKFlow_raw' and r['K']==10)
            axes[1].scatter(raw['limit_violation_count']/raw['candidate_count']*100,raw['rotation_mean_deg'],label=name,color=colors[name])
        values=sorted([r for r in synthetic if r['model']=='v2_20k' and r['method']=='uniform_pose_LM'],key=lambda r:r['K'])
        axes[0].plot([r['K'] for r in values],[100*r['target_success_rate'] for r in values],'k--o',label='Uniform + same LM')
        axes[0].set(xscale='log',xlabel='Candidates per target',ylabel='Target coverage after 15 LM steps (%)',ylim=(35,102))
        axes[0].set_xticks([1,10,175],['1','10','175'])
        axes[1].set(xlabel='Raw candidates outside joint limits (%)',ylabel='Raw mean rotation error (deg)')
        axes[0].legend(fontsize=7);axes[1].legend(fontsize=7);fig.suptitle('Frozen fresh FK targets (n=1000); kinematics only')
        fig.tight_layout();fig.savefig(out/'fresh_models.png',dpi=180);fig.savefig(out/'fresh_models.pdf');plt.close(fig)
    print({'complete_models':len(set(r['model'] for r in synthetic)),'complete_fast_cohorts':list(complete),'full162':cmp})


if __name__=='__main__':main()
