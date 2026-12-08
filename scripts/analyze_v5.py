"""Public scalar V5 accounting; pending, failed and supplemental results stay separate."""
import csv,argparse
from collections import Counter
import numpy as np
from v5_common import *
PUBLIC=ROOT/'results/aggregate/v5'
def table(name,rows):
    if not rows:return
    PUBLIC.mkdir(parents=True,exist_ok=True)
    with (PUBLIC/(name+'.csv')).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(rows)
def maybe(p):return read(p) if Path(p).exists() else {}
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--final',action='store_true');args=parser.parse_args()
    PUBLIC.mkdir(parents=True,exist_ok=True);selection=maybe(OUT/'selected.json');vi=maybe(OUT/'validation_index.json')
    ai=maybe(OUT/'audit_initial/index.json');af=maybe(OUT/'audit_final/index.json');ad=maybe(OUT/'audit_dense/index.json')
    ci=maybe(OUT/'containment_initial/index.json');cf=maybe(OUT/'containment_final/index.json');cd=maybe(OUT/'containment_dense/index.json')
    attempts=[];paths=[];sensitivity=[];simulations=[];raw_audit=[];final_manifest=[];diagnostics=[];initial_diagnostics=[]
    for row in population():
        task=row['task'];r=initial(row);selected=selection.get(task,{});v=vi.get(task,{})
        im=read((ROOT/r['initial_path']).parent/'metrics.json')
        with np.load(ROOT/r['pool']) as pool:missing_pose=int((~pool['pose_eligible'].any(0)).sum())
        initial_diagnostics.append(dict(task=task,reused=row['reused'],initial_success=r['initial_success'],measured_seconds=r['initial_seconds'],
            over_50s=r['initial_seconds']>50,missing_pose_candidate_nodes=missing_pose,
            failed_conditions=';'.join(k for k,value in im.get('conditions',{}).items() if not value),
            position_max_mm=im.get('pos_err_mm',{}).get('max'),rotation_max_deg=im.get('rot_err_deg',{}).get('max'),
            revolute_step_deg=im.get('mjac_revolute_deg'),prismatic_step_mm=im.get('mjac_prismatic_mm'),
            self_collision_states=im.get('self_colliding_states'),environment_collision_states=im.get('env_colliding_states')))
        audit=read(ROOT/ai[task]['directory']/'summary.json') if task in ai else None
        collision_initial=ci.get(task,{}).get('passed',False)
        if audit:
            result=audit['results'];raw_audit.append(dict(task=task,nodes=audit['nodes'],queries=audit['queries'],source_node_hits=result['source']['node_intersections'],source_intermediate_hits=result['source']['intermediate_intersections'],
                lod_node_hits=result['lod']['node_intersections'],lod_intermediate_hits=result['lod']['intermediate_intersections'],self_node_hits=result['self']['node_intersections'],self_intermediate_hits=result['self']['intermediate_intersections'],
                source_sampled_min_mm=result['source']['sampled_min_mm'],source_interval_lower_mm=result['source']['interval_lower_mm'],lod_sampled_min_mm=result['lod']['sampled_min_mm'],
                self_sampled_min_mm=result['self']['sampled_min_mm'],self_interval_lower_mm=result['self']['interval_lower_mm'],
                audit_seconds=audit['seconds'],unresolved_leaves=audit['unresolved_leaves'],source_lod_hit_disagreements=audit['source_lod_hit_disagreements']))
        geom=bool(af.get(task,{}).get('passed') and ad.get(task,{}).get('passed') and cf.get(task,{}).get('passed') and cd.get(task,{}).get('passed'))
        simfile=OUT/'validation'/task/'isaac/validation.json';sim=maybe(simfile);all_runs=[]
        if selected:
            all_runs.append(dict(version='primary',selection=selected,geometry=geom,validation=v,sim=sim,simfile=simfile,
                final_audit=af.get(task,{}).get('directory'),dense_audit=ad.get(task,{}).get('directory')))
        for folder in sorted((OUT/'supplements').glob('*')):
            ss=maybe(folder/'selected.json').get(task)
            if not ss:continue
            vv=maybe(folder/'validation_index.json').get(task,{});sf=folder/'validation'/task/'isaac/validation.json';s=maybe(sf)
            all_runs.append(dict(version=folder.name,selection=ss,geometry=vv.get('status')=='DENSE_READY',validation=vv,sim=s,simfile=sf,final_audit=vv.get('final_audit'),dense_audit=vv.get('dense_audit')))
        for run in all_runs:
            s=run['sim'];ss=run['selection'];assert sha(ROOT/ss['path'])==ss['sha256']
            m=maybe((ROOT/ss['path']).parent/'metrics.json')
            run['command_step_passed']=False;rail_step=None;joint_step=None
            if run['validation'].get('dense_reference'):
                commands=load(ROOT/run['validation']['dense_reference'])['q'].astype(np.float64)
                delta=np.abs(np.diff(commands,axis=0));rail_step=float(delta[:,0].max()*1000);joint_step=float(np.rad2deg(delta[:,1:]).max())
                run['command_step_passed']=rail_step<=2+1e-9 and joint_step<=.5+1e-10
            flags=[]
            if m.get('timesteps_without_pose_candidate',0):flags.append('pose_candidate_shortage')
            if m.get('timesteps_without_clear_candidate',0):flags.append('clear_candidate_shortage')
            if m.get('mask_incomplete'):flags.append('mask_budget')
            for condition,passed in m.get('conditions',{}).items():
                if not passed:flags.append(condition)
            if not ss['surface_online_passed'] and m.get('interval') and not m['interval'].get('passed'):flags.append('online_interval_not_certified')
            if ss['surface_online_passed'] and not run['geometry']:flags.append(run['validation'].get('status','independent_geometry_pending'))
            if run['validation'].get('dense_pose_status')=='FAILED':flags.append('dense_reference_TCP')
            if s and s.get('status')!='PASSED':flags.append('Isaac_TCP')
            if rail_step is not None and not run['command_step_passed']:flags.append('command_step_quantization')
            diagnostics.append(dict(task=task,version=run['version'],selection_kind=ss['kind'],failure_flags=';'.join(flags),
                reason=m.get('reason',''),missing_pose_nodes=m.get('timesteps_without_pose_candidate'),missing_clear_nodes=m.get('timesteps_without_clear_candidate'),
                position_max_mm=m.get('pos_err_mm',{}).get('max'),rotation_max_deg=m.get('rot_err_deg',{}).get('max'),
                prismatic_step_mm=m.get('mjac_prismatic_mm'),revolute_step_deg=m.get('mjac_revolute_deg'),
                evidence=str((ROOT/ss['path']).parent.relative_to(ROOT))))
            reused_initial=row['reused'] if run['version']=='primary' else task in maybe(OUT/'supplements'/run['version']/'numeric_historical_reuse.json')
            attempts.append(dict(task=task,version=run['version'],selection_kind=ss['kind'],initial_historical_reuse=reused_initial,surface_online_passed=ss['surface_online_passed'],
                independent_geometry_passed=run['geometry'],dense_target_passed=run['validation'].get('dense_pose_status')=='PASSED',initial_seconds=ss['initial_seconds'],
                cached_reselection_seconds=0 if ss['kind']=='dense_target_TCP_refinement' else ss['reselection_new_seconds'],
                dense_refinement_seconds=ss['reselection_new_seconds'] if ss['kind']=='dense_target_TCP_refinement' else 0,
                command_step_passed=run['command_step_passed'],command_rail_step_mm=rail_step,command_joint_step_deg=joint_step,
                command_resampling_seconds=ss.get('command_resampling_seconds',0),
                simulated=bool(s),simulation_passed=s.get('status')=='PASSED',
                dense_states=s.get('sample_count'),tcp_position_max_mm=s.get('position_max_mm'),tcp_rotation_max_deg=s.get('rotation_max_deg'),path_sha256=ss['sha256']))
            if s:
                assert sha(run['simfile'].parent/'measurements.npz')==s['measurement_sha256']
                simulations.append(dict(task=task,version=run['version'],states=s['sample_count'],passed=s['status']=='PASSED',position_max_mm=s['position_max_mm'],rotation_max_deg=s['rotation_max_deg'],
                    fk_position_max_mm=s['fk_position_max_mm'],fk_rotation_max_deg=s['fk_rotation_max_deg'],reference_sha256=s['reference_sha256'],measurement_sha256=s['measurement_sha256']))
        chosen=next((run for run in all_runs if run['geometry'] and run['command_step_passed'] and run['validation'].get('dense_pose_status')=='PASSED' and run['sim'].get('status')=='PASSED'),None)
        family=None
        if chosen:
            cfg={} if chosen['version']=='primary' else read(OUT/'supplements'/chosen['version']/'config.json')
            family=cfg.get('candidate_source',cfg.get('method','flow'))
            if family=='existing_flow_path_dense_TCP_refinement':family='flow'
            assert family in ['flow','numeric'],family
        latest=chosen or next((run for run in all_runs if run['geometry']),all_runs[-1] if all_runs else None)
        status='PASSED' if chosen else ('TCP_VALIDATION_FAILED' if args.final else 'SIMULATION_PENDING_OR_TCP_FAILED') if latest and latest['geometry'] else 'PLANNING_OR_GEOMETRY_FAILED' if latest else 'PENDING'
        final_audit=read(ROOT/chosen['final_audit']/'summary.json') if chosen else None
        dense_audit=read(ROOT/chosen['dense_audit']/'summary.json') if chosen else None
        if chosen:
            ref=ROOT/chosen['validation']['dense_reference'];measure=chosen['simfile'].parent/'measurements.npz';d=load(ref);meas=load(measure)
            assert sha(ref)==chosen['sim']['reference_sha256'] and np.array_equal(d['q'],meas['q'])
            assert sha(ROOT/chosen['selection']['path'])==chosen['selection']['sha256']
            commands=d['q'].astype(np.float64)
            assert np.max(np.abs(np.diff(commands[:,0])))*1000<=2+1e-9
            assert np.max(np.abs(np.diff(commands[:,1:],axis=0)))*180/np.pi<=.5+1e-10
            final_manifest.append(dict(task=task,version=chosen['version'],candidate_source=family,path=chosen['selection']['path'],path_sha256=chosen['selection']['sha256'],
                dense_reference=str(ref.relative_to(ROOT)),reference_sha256=sha(ref),measurements=str(measure.relative_to(ROOT)),measurement_sha256=sha(measure),
                final_audit=chosen['final_audit'],dense_audit=chosen['dense_audit'],states=len(d['q']),original_target=row['target'],original_target_sha256=row['target_sha256']))
        reused_reselection=read((ROOT/selected['path']).parent/'metrics.json')['measured_incremental_seconds'] if selected.get('kind')=='reused_v42_reselection' else 0.
        paths.append(dict(task=task,robot=row['robot'],initial_reused=row['reused'],initial_success=r['initial_success'],initial_seconds=r['initial_seconds'],
            initial_audited=audit is not None,initial_source_min_mm=audit['results']['source']['sampled_min_mm'] if audit else None,
            primary_selection_kind=selected.get('kind'),primary_reselection_seconds=selected.get('reselection_new_seconds'),reused_v42_reselection_seconds=reused_reselection,primary_geometry_passed=geom,
            final_status=status,final_version=chosen['version'] if chosen else None,final_candidate_source=family,final_states=chosen['sim']['sample_count'] if chosen else None,
            final_position_max_mm=chosen['sim']['position_max_mm'] if chosen else None,final_rotation_max_deg=chosen['sim']['rotation_max_deg'] if chosen else None,
            final_source_sampled_min_mm=final_audit['results']['source']['sampled_min_mm'] if final_audit else None,
            final_source_interval_lower_mm=final_audit['results']['source']['interval_lower_mm'] if final_audit else None,
            dense_source_sampled_min_mm=dense_audit['results']['source']['sampled_min_mm'] if dense_audit else None,
            dense_source_interval_lower_mm=dense_audit['results']['source']['interval_lower_mm'] if dense_audit else None,
            dense_lod_sampled_min_mm=dense_audit['results']['lod']['sampled_min_mm'] if dense_audit else None,
            dense_lod_interval_lower_mm=dense_audit['results']['lod']['interval_lower_mm'] if dense_audit else None,
            dense_self_sampled_min_mm=dense_audit['results']['self']['sampled_min_mm'] if dense_audit else None,
            dense_self_interval_lower_mm=dense_audit['results']['self']['interval_lower_mm'] if dense_audit else None,
            final_path_sha256=chosen['selection']['sha256'] if chosen else None))
    for margin in [0,5,10,20]:
        accepted=0;geometry_only=0;observed_violations=0;unresolved=0;containment_rejected=0
        for row in population():
            if row['task'] not in ai:continue
            r=initial(row);a=read(ROOT/ai[row['task']]['directory']/'summary.json')
            accepted+=bool(r['initial_success'] and clear(a,margin) and ci.get(row['task'],{}).get('passed',False))
            geometry_only+=bool(clear(a,margin) and ci.get(row['task'],{}).get('passed',False))
            results=a['results'];known=any(z['node_intersections'] or z['intermediate_intersections'] for z in results.values()) or min(results['source']['sampled_min_mm'],results['lod']['sampled_min_mm'])<=margin
            observed_violations+=known
            unresolved+=not clear(a,margin) and not known
            containment_rejected+=row['task'] in ci and not ci[row['task']]['passed']
        sensitivity.append(dict(nominal_environment_margin_mm=margin,population=162,audited=len(ai),inclusion_checked=len(ci),accepted=accepted,
            geometry_only_certified=geometry_only,observed_surface_or_margin_violation=observed_violations,interval_not_certified_without_observed_violation=unresolved,containment_rejected=containment_rejected))
    per_robot=[]
    for robot in ['R11','R12','R21','R22']:
        rs=[r for r in paths if r['robot']==robot]
        per_robot.append(dict(robot=robot,population=len(rs),initial_success=sum(r['initial_success'] for r in rs),
            primary_geometry_passed=sum(r['primary_geometry_passed'] for r in rs),final_simulation_passed=sum(r['final_status']=='PASSED' for r in rs),
            final_flow_passed=sum(r['final_status']=='PASSED' and r['final_candidate_source']=='flow' for r in rs),
            final_numeric_rescue_passed=sum(r['final_status']=='PASSED' and r['final_candidate_source']=='numeric' for r in rs),
            final_command_states=sum(r['final_states'] or 0 for r in rs)))
    table('task_results',paths);table('all_attempts',attempts);table('initial_geometry_audit',raw_audit);table('clearance_sensitivity',sensitivity);table('simulation_attempts',simulations);table('robot_results',per_robot);table('attempt_diagnostics',diagnostics);table('initial_diagnostics',initial_diagnostics)
    timings=[]
    def timing(stage,values):
        if values:timings.append(dict(stage=stage,attempts=len(values),total_s=float(np.sum(values)),median_s=float(np.median(values)),p90_s=float(np.percentile(values,90)),max_s=float(np.max(values)),measured_over_50s=sum(v>50 for v in values)))
    timing('primary_initial_new129',[r['initial_seconds'] for r in paths if not r['initial_reused']])
    timing('primary_initial_historical33',[r['initial_seconds'] for r in paths if r['initial_reused']])
    timing('primary_new_cached_reselection',[r['primary_reselection_seconds'] for r in paths if r['primary_reselection_seconds']])
    timing('historical_v42_reselection4',[r['reused_v42_reselection_seconds'] for r in paths if r['reused_v42_reselection_seconds']])
    for version in sorted({r['version'] for r in attempts if r['version']!='primary'}):
        rr=[r for r in attempts if r['version']==version]
        timing(version+'_initial_new',[r['initial_seconds'] for r in rr if r['initial_seconds'] and not r['initial_historical_reuse']])
        timing(version+'_initial_historical',[r['initial_seconds'] for r in rr if r['initial_seconds'] and r['initial_historical_reuse']])
        for field in ['cached_reselection_seconds','dense_refinement_seconds','command_resampling_seconds']:timing(version+'_'+field,[r[field] for r in rr if r[field]])
    table('planning_timing',timings)
    stages=[]
    for name,path in [('primary_initial',OUT/'initial_execution.json')]+[(p.parent.name+'_'+p.stem,p) for p in sorted((OUT/'supplements').glob('*/*_completed.json'))]:
        d=maybe(path)
        if 'started_unix' in d and 'finished_unix' in d:
            stages.append(dict(stage=name,wall_seconds=d['finished_unix']-d['started_unix'],status=d.get('status'),
                includes='Stage initialization and IO; independent stages may overlap; not an online planning budget',evidence=str(path.relative_to(ROOT))))
    table('stage_runtime',stages)
    write(OUT/'final_selection.json',dict(finalized=args.final,selection=final_manifest,failed_tasks=[r['task'] for r in paths if r['final_status']!='PASSED']))
    if args.final:
        assert len(ai)==len(ci)==len(selection)==len(vi)==162
        assert (OUT/'audit_dense/completed.json').exists()
        assert all((p.parent/'validated.json').exists() for p in (OUT/'supplements').glob('*/config.json'))
        assert all(r['simulated'] for r in attempts if r['independent_geometry_passed'])
    summary=dict(status='COMPLETED_WITH_MODEL_SCOPE_LIMITS' if args.final else 'RUNNING_NOT_FINAL',tasks=162,new_initial=129,reused_initial=33,initial_success=sum(r['initial_success'] for r in paths),
        initial_audits=len(ai),initial_inclusion=len(ci),primary_selections=dict(Counter(r.get('kind') for r in selection.values())),
        primary_geometry_accepted=sum(r['primary_geometry_passed'] for r in paths),final_simulation_passed=sum(r['final_status']=='PASSED' for r in paths),
        final_command_states=sum(r['final_states'] or 0 for r in paths),all_simulation_attempts=len(simulations),all_attempted_command_states=sum(r['states'] for r in simulations),
        per_robot=per_robot,scope='Industrial Nominal Simulation; independent single windows, fixed nominal model; no physical safety or dynamics claim')
    summary.update(final_failures=162-summary['final_simulation_passed'] if args.final else None,currently_not_accepted=162-summary['final_simulation_passed'],final_version_counts=dict(Counter(r['final_version'] for r in paths if r['final_status']=='PASSED')),
        final_candidate_source_counts=dict(Counter(r['final_candidate_source'] for r in paths if r['final_status']=='PASSED')),
        final_position_max_mm=max((r['final_position_max_mm'] for r in paths if r['final_status']=='PASSED'),default=None),
        final_rotation_max_deg=max((r['final_rotation_max_deg'] for r in paths if r['final_status']=='PASSED'),default=None))
    for field in ['dense_source_sampled_min_mm','dense_source_interval_lower_mm','dense_lod_sampled_min_mm','dense_lod_interval_lower_mm','dense_self_sampled_min_mm','dense_self_interval_lower_mm']:
        summary[field]=min((r[field] for r in paths if r['final_status']=='PASSED'),default=None)
    write(PUBLIC/'summary.json',summary);print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
