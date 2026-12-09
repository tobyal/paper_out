"""Publish aggregate diagnostics and recheck the one selected hybrid replay from disk."""
import csv
from collections import Counter
import numpy as np
from industrial_cppflow.geometry import angular_distance
from v51_cached_graph import NEW, inputs, search
from v5_common import ROOT,OUT,read,write,load,sha

def csv_table(path, rows):
    with path.open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in rows for k in row)),lineterminator='\n')
        writer.writeheader();writer.writerows(rows)

def main():
    pub=ROOT/'results/aggregate/v51'
    pub.mkdir(parents=True,exist_ok=True)
    tasks=[];nodes=[];pools=[];rail=[];anchor=[]
    for p in sorted((NEW/'graph').glob('*/result.json')):
        g=read(p);t=g['task'];wr=read(NEW/'wrist'/(t+'.json'))
        assert len(wr['nodes'])==len(g['layers'])
        for s in g['pools']:
            pools.append(dict(task=t,**{k:v for k,v in s.items() if k!='source'}))
        for node,w in zip(g['layers'],wr['nodes']):
            assert node['node']==w['node']
            nodes.append(dict(task=t,**node,link6_upper_mm=w['link6_upper_mm'],link5_upper_mm=w.get('link5_upper_mm'),wrist_bound_below_20=w['node'] in wr['blocked']))
        gaps=[x['node'] for x in g['layers'] if x['candidates']==0]
        zero=[x['node'] for x in g['layers'] if x['source_zero_clear']==0]
        pose=[x['node'] for x in g['layers'] if x['pose']==0]
        r=dict(task=t,nodes=len(g['layers']),pose_gaps=len(pose),source_contact_or_pose_gaps=len(zero),clear_gaps=len(gaps),
               gap_first=min(gaps,default=None),gap_last=max(gaps,default=None),clear_gap_indices=' '.join(map(str,gaps)),
               cache_bottleneck_ratio=g['ratio'],wrist_impossible_nodes=len(wr['blocked']))
        if wr['blocked']:
            w=min(wr['nodes'],key=lambda x:min(x['link6_upper_mm'],x.get('link5_upper_mm',np.inf)))
            fixed=w['link6_upper_mm']<=w.get('link5_upper_mm',np.inf)
            components=['source/frame','source/lower','source/doors','lod/frame','lod/lower','lod/doors']
            r.update(classification='nominal_wrist_constraint_conflict',witness_node=w['node'],witness_link='link_6' if fixed else 'link_5',
                     witness_obstacle=components[np.argmin(w['link6_mm'])] if fixed else 'minimum over modeled surfaces at each roll angle',
                     upper_mm=min(w['link6_upper_mm'],w.get('link5_upper_mm',np.inf)),link5_angular_grid=w.get('angular_grid'))
        elif gaps:
            check=read(NEW/'rail'/t/'result.json')
            z=check['records'][-1]
            measure=read(NEW/'gap_distance'/(t+'.json'))
            assert z['checked']==z['candidates'] and not z['free'] and measure['all_sample_upper_mm']<20
            first=max(z['first_hit_pairs'],key=z['first_hit_pairs'].get)
            r.update(classification='sampled_gap_no_global_certificate',witness_node=z['node'],grid_candidates=z['checked'],
                     most_frequent_first_pair=first,first_pair_count=z['first_hit_pairs'][first],sample_max_lower_mm=measure['best_sample_lower_mm'],
                     sample_max_upper_mm=measure['all_sample_upper_mm'],gap_tested_cached=measure['cached'])
            for key,value in z['first_hit_pairs'].items():
                rail.append(dict(task=t,node=z['node'],rail_positions=z['rails'],fk_valid=z['candidates'],tested=z['checked'],qualified=z['free'],
                                 first_rejected_pair=key,count=value,max_fk_position_mm=z['max_fk_position_mm'],max_fk_orientation_deg=z['max_fk_orientation_deg'],seconds=check['seconds']))
        else:r.update(classification='hybrid_chain')
        if (NEW/'anchor'/t/'result.json').exists():
            a=read(NEW/'anchor'/t/'result.json')
            anchor.append(dict(task=t,projected_seed_rows=a['refined_seeds'],pose_valid_states=a['eligible_before_collision'],qualified_states=a['additional_clear'],remaining_gaps=len(a['gaps']),wall_seconds=a['seconds'],accepted=a['passed']))
        tasks.append(r)
    assert len(tasks)==21
    t='R11_W030'
    row,q,valid,flags,source=inputs(t);start=0;ratios={}
    for name,s in zip(['flow64','flow175','numeric175'],source):
        end=start+s['k'];ratios[name]=search(q[start:end],valid[start:end])[1];start=end
    ratios['flow_only_union']=search(q[:239],valid[:239])[1]
    layers,ratios['all_pools'],chain=search(q,valid)
    saved=load(NEW/'graph'/t/'minimax_chain.npz')['q'];assert np.array_equal(chain,saved)
    labels=np.repeat(['flow64','flow175','numeric175'],[s['k'] for s in source])
    origins=Counter()
    for j,state in enumerate(saved):
        matching=labels[valid[:,j] & (q[:,j]==state).all(1)]
        assert len(np.unique(matching))==1
        origins[matching[0]]+=1
    folder=NEW/'validation'/t
    checks=read(folder/'verification.json')
    assert all(checks[k]['clear'] and checks[k]['containment'] for k in ['original_nodes','commands'])
    chosen=read(NEW/'commands'/t/'selected.json');sim=read(folder/'isaac/validation.json')
    assert (sim['source_sha256']==sha(ROOT/'scripts/v5_isaac_batch.py') and sim['reference_sha256']==chosen['reference_sha256']==sha(ROOT/chosen['reference']))
    assert sha(folder/'isaac/measurements.npz')==sim['measurement_sha256'] and sim['status']=='PASSED'
    m=load(folder/'isaac/measurements.npz');z=load(ROOT/chosen['reference'])
    assert np.array_equal(z['q'],m['q']) and np.array_equal(z['nominal_tcp_target'],m['reference_tcp'])
    assert chosen['parent_sha256']==sha(NEW/'graph'/t/'minimax_chain.npz')
    pos=np.linalg.norm(m['reference_tcp'][:,:3]-m['measured_tcp'][:,:3],axis=1)*1000
    rot=np.rad2deg(angular_distance(m['reference_tcp'][:,3:],m['measured_tcp'][:,3:]))
    assert abs(pos.max()-sim['position_max_mm'])<1e-8 and abs(rot.max()-sim['rotation_max_deg'])<1e-5
    assert pos.max()<=.1 and rot.max()<=.1
    session=read(NEW/'isaac_session/execution.json')
    assert session['exit_code']==0 and read(NEW/'isaac_session/completed.json')['tasks']==1
    geometry=read(folder/'commands_fcl/summary.json')['results']
    next(r for r in tasks if r['task']==t)['classification']='validated_hybrid_cached_rescue'
    counts=Counter(r['classification'] for r in tasks)
    baseline=read(ROOT/'results/aggregate/v5/summary.json')
    summary=dict(base_commit='fc229b4',status='COMPLETED',v5_original=baseline['final_simulation_passed'],population=baseline['tasks'],
                 failures_studied=21,classes=counts,newly_accepted=1,cumulative_with_supplement=baseline['final_simulation_passed']+1,
                 v5_hash_check=read(NEW/'v5_baseline_verification.json'),wrist_crosscheck_states=read(NEW/'crosscheck.json')['compared_states'],
                 task=t,states=len(pos),isaac_position_max_mm=sim['position_max_mm'],isaac_orientation_max_deg=sim['rotation_max_deg'],
                 source_interval_lower_mm=geometry['source']['interval_lower_mm'],lod_interval_lower_mm=geometry['lod']['interval_lower_mm'],
                 self_interval_lower_mm=geometry['self']['interval_lower_mm'],source_sampled_min_mm=geometry['source']['sampled_min_mm'],
                 max_rail_step_mm=chosen['dense']['mjac_prismatic_mm'],max_joint_step_deg=chosen['dense']['mjac_revolute_deg'],
                 selection_provenance=dict(origins),step_ratio_by_pool=ratios,target_sha256=chosen['target_sha256'],
                 reference_sha256=sim['reference_sha256'],measurement_sha256=sim['measurement_sha256'])
    fine=[read(f) for f in sorted((NEW/'fine_rail').glob('*/result.json'))]
    assert len(fine)==2 and all(x['complete'] and x['free']==0 for x in fine)
    controls=read(NEW/'controls.json')
    assert controls['status']=='PASSED'
    summary['diagnostic_controls']=controls
    for name,rows in [('tasks',tasks),('nodes',nodes),('pools',pools),('rail_probe',rail),('anchor_trials',anchor),('fine_rail',fine)]:csv_table(pub/(name+'.csv'),rows)
    write(pub/'summary.json',summary)
    print(summary,flush=True)
if __name__=='__main__':main()
