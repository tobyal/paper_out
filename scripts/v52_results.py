"""Assemble publishable scalar tables only after all independent checks finish."""
import csv
from collections import Counter
import numpy as np
from v5_common import ROOT,read,write,load,sha,population
from industrial_cppflow.geometry import angular_distance
OUT=ROOT/'results/v52';PUB=ROOT/'results/aggregate/v52';V51=ROOT/'results/aggregate/v51'
def table(name,rows):
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with (PUB/(name+'.csv')).open('w',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fields,lineterminator='\n');w.writeheader();w.writerows(rows)
def csvrows(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def main():
    PUB.mkdir(parents=True,exist_ok=True)
    cross=read(OUT/'crosscheck.json');ctl=read(OUT/'controls.json');frozen=read(OUT/'frozen.json');assert all(v['status']=='PASSED' for v in [cross,ctl,frozen])
    base={r['task']:r for r in csvrows(V51/'tasks.csv') if 'rescue' not in r['classification']};assert len(base)==20
    configs=read(OUT/'sensitivity_config.json')['translation_mm'];wr=[];sens=[]
    sets={}
    for key in configs:
        xs=[read(p) for p in sorted((OUT/'wrist'/key).glob('*.json'))];assert len(xs)==162
        sets[key]={x['task'] for x in xs if x['witness']}
        for x in xs:
            w=x['witness'] or {};wr.append(dict(config=key,task=x['task'],nodes=x['nodes'],nodes_examined=x['examined'],certificate=bool(w),witness_node=w.get('node'),link=w.get('link'),clearance_upper_mm=w.get('upper_mm'),roll_grid=w.get('roll_count'),undecided_roll_nodes=x['inconclusive_roll_nodes']))
    vary=[]
    for p in sorted((OUT/'variant_paths').glob('*/*/result.json')):
        z=read(p);assert z['ratio'] is None and z['records'][-1]['qualified']==0
        for a in z['records']:vary.append(dict(config=z['config'],task=z['task'],**a,seconds=z['seconds']))
    assert len(vary)==13
    for k,v in configs.items():
        sens.append(dict(config=k,translation_x_mm=v[0],translation_y_mm=v[1],translation_z_mm=v[2],tasks=162,wrist_conflicts=len(sets[k]),newly_blocked=' '.join(sorted(sets[k]-sets['nominal590'])),reopened=' '.join(sorted(sets['nominal590']-sets[k])),variant_planning_attempts=sum(x['config']==k for x in vary)))
    table('wrist_screen',wr);table('tool_sensitivity',sens);table('variant_trials',vary)
    evidence=read(OUT/'tool_evidence.json');table('tool_mapping',[{k:x[k] for k in ['task','robot','tool','wobj']} for x in evidence['source_task_mapping']])
    tasks=[];nodes=[];regions=[];total=0;new_layers=0
    for t,b in sorted(base.items()):
        a=read(OUT/'adapt/nominal590'/t/'result.json')['records'][0];j=a['node']
        c=next((x for x in cross['records'] if x['task']==t and x['role']=='cached_or_rebranched'),{})
        g=read(ROOT/'results/v51/graph'/t/'result.json');p=OUT/'local'/t/'result.json'
        row=dict(task=t,nodes=int(b['nodes']),old_gaps=int(b['clear_gaps']),gaps_after=int(b['clear_gaps']),witness=j,best_observed_mm=a['best_mm'],initial_states_at_witness=a['tested_initial'],witness_eligible_original=g['layers'][j]['pose'],witness_source_mm=c.get('source_min_mm'),witness_lod_mm=c.get('lod_min_mm'),closest_pair=' '.join(c.get('closest_pair',[])),source_intersection=c.get('source_hit'),lod_intersection=c.get('lod_hit'),certificate_upper_mm=b.get('upper_mm'),certificate_obstacle=b.get('witness_obstacle'),class_name='wrist_bound' if t in sets['nominal590'] else 'finite_search')
        row['certificate_node']=b['witness_node'] if row['class_name']=='wrist_bound' else None
        row['certificate_link']=b['witness_link'] if row['class_name']=='wrist_bound' else None
        rows=g['layers']
        if p.exists():
            cur=read(p);rows=cur['layers'];assert cur['ratio'] is None
            row['gaps_after']=sum(not x['candidates'] for x in rows);row['local_seconds']=cur['seconds']
            row['qualified_projections']=cur['qualified_projections'];row['attempted_projections']=cur['projected']
            row['interval_segments']=' '.join(f"{s['first']}-{s['last']}" for s in cur['local_segments'] if s.get('interval',{}).get('passed'))
            folder=OUT/'continuous'/t
            for polish in cur['polish']:
                n=polish['node'];before=read(folder/f'{n}.json');total+=before['tested']
                cc=next(x for x in cross['records'] if x['task']==t and x['node']==n and x['role']=='polished')
                nodes.append(dict(task=t,node=n,continuous_best_mm=before['best_mm'],polished_best_mm=polish['after_mm'],qualified_in_continuous=before['qualified'],qualified_union=rows[n]['candidates'],tested=before['tested'],self_and_pose_ok=before['pose_valid_and_self_free'],closest_pair=' '.join(cc['closest_pair']),source_mm=cc['source_min_mm'],lod_mm=cc['lod_min_mm'],source_hit=cc['source_hit'],lod_hit=cc['lod_hit'],tested_min_wrist_tilt_deg=before['singular_min_examined_deg'],singular_splits=before['singular_splits_tested'],seconds=before['seconds']))
            subset=[x for x in nodes if x['task']==t];tight=min(subset,key=lambda x:x['polished_best_mm'])
            row['tightest_tested_node']=tight['node'];row['tightest_tested_best_mm']=tight['polished_best_mm'];new_layers+=row['old_gaps']-row['gaps_after']
        row['covered_nodes']=len(rows)-row['gaps_after'];row['finite_pool_full_chain']=False
        row['gap_indices']=' '.join(str(x['node']) for x in rows if not x['candidates'])
        tasks.append(row)
    table('difficult_tasks',tasks);table('continuous_nodes',nodes)
    for variant in ['segments','segments_trim']:
        geo={r['task']:r for r in read(OUT/variant/'geometry.json')}
        for r in read(OUT/variant/'queue.json')['tasks']:
            file=ROOT/r['reference'];report=read(ROOT/r['output']/'validation.json');mfile=ROOT/r['output']/'measurements.npz';d=load(file);m=load(mfile)
            assert sha(file)==report['reference_sha256']==r['reference_sha256']==geo[r['task']]['reference_sha256']
            assert sha(mfile)==report['measurement_sha256'] and np.array_equal(m['q'],d['q']) and np.array_equal(d['nominal_tcp_target'],m['reference_tcp'])
            pe=np.linalg.norm(m['reference_tcp'][:,:3]-m['measured_tcp'][:,:3],axis=1)*1000;re=np.rad2deg(angular_distance(m['reference_tcp'][:,3:],m['measured_tcp'][:,3:]))
            assert np.allclose(pe,m['tcp_position_error_mm']) and np.allclose(re,m['tcp_rotation_error_deg'])
            g=geo[r['task']];status=bool(g['geometry'] and g['containment'] and pe.max()<=.1 and re.max()<=.1)
            regions.append(dict(run=variant,segment=r['task'],states=len(m['q']),source_lower_mm=g['lower_mm']['source'],lod_lower_mm=g['lower_mm']['lod'],self_lower_mm=g['lower_mm']['self'],fcl_queries=g['queries'],clearance_pass=g['geometry'],containment_pass=g['containment'],sim_pass=report['status']=='PASSED',position_max_mm=float(pe.max()),rotation_max_deg=float(re.max()),joint_and_sim_pass=status,reference_sha256=sha(file),measurement_sha256=sha(mfile)))
    table('local_segment_validation',regions)
    prior=read(V51/'summary.json');allrows=csvrows(ROOT/'results/aggregate/v5/task_results.csv')
    complete=[]
    for x in allrows:
        t=x['task'];origin='V5' if x['final_status']=='PASSED' else 'V5.1' if t==prior['task'] else None
        assert bool(origin)==(t not in base)
        complete.append(dict(task=t,robot=x['robot'],whole_path_passed=bool(origin),verified_in=origin,nominal_wrist_certificate=t in sets['nominal590']))
    table('whole_path_status',complete)
    assert sum(x['whole_path_passed'] for x in complete)==142
    summary=dict(population=162,v5=141,v51_cumulative=142,whole_paths_new=0,whole_paths_cumulative=142,whole_paths_failed=20,new_whole_path_isaac_runs=0,robot_passed=dict(Counter(x['robot'] for x in complete if x['whole_path_passed'])),newly_filled_missing_nodes=new_layers,continuous_nodes=len(nodes),continuous_trials=total,local_added_states_fcl_checked=cross['added_fcl_states'],max_distance_disagreement_mm=cross['worst_clipped_distance_disagreement_mm'],local_replays=regions,tool_sensitivity=sens,calibrated_replacement_identified=False,alternative_full_population_motion_success=None,private_hash_checks=frozen['records'],tool_usage=dict(Counter(r['tool'] for r in evidence['source_task_mapping'])),test_command_passed=25,variant_trial_count=len(vary))
    assert '25 passed' in (OUT/'tests_upstream.log').read_text()
    write(PUB/'summary.json',summary)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(10,3.25),sharey=True)
    for ax,t in zip(axes,['R11_W009','R11_W043','R21_W044']):
        xs=sorted([x for x in nodes if x['task']==t],key=lambda x:x['node'])
        ax.axhline(20,color='#b33d26',ls='--',lw=1)
        ax.plot([x['node'] for x in xs],[x['polished_best_mm'] for x in xs],'-o',color='#276486',ms=3)
        ax.set_title(t);ax.set_xlabel('Process node (zero-based)');ax.grid(axis='y',alpha=.2);ax.set_ylim(-1,23)
    axes[0].set_ylabel('Best sampled clearance (mm)');axes[0].text(22,20.7,'20 mm',color='#b33d26',fontsize=8)
    fig.tight_layout();fig.savefig(PUB/'local_clearance.png',dpi=180);plt.close(fig)
if __name__=='__main__':main()
