"""Publish only derived V3 statistics; preserve cohorts and all failure rows."""
import csv,json,collections
from pathlib import Path
import numpy as np
import xml.etree.ElementTree as ET
from industrial_cppflow.io import read_json,write_json,sha256

ROOT=Path('results/v3');OUT=Path('results/aggregate/v3');OUT.mkdir(parents=True,exist_ok=True)
rows=[];summaries=[]
for ledger in sorted(ROOT.glob('*/ledger.json')):
    data=read_json(ledger);cohort=ledger.parent.name
    exclusion=read_json(ledger.parent/'resource_exclusion.json') if (ledger.parent/'resource_exclusion.json').exists() else {}
    if 'runs' not in data:continue
    group=collections.defaultdict(list)
    for record in data['runs']:
        method=record.get('method',record.get('variant'));seed=record.get('seed',read_json(ledger.parent/'manifest.json').get('seed',0))
        if 'variant' in record:run=ledger.parent/record['task_id']/record['variant']
        else:run=ledger.parent/record['task_id']/method/f'seed{seed}'
        metric=read_json(run/'metrics.json')
        error=metric.get('error','')
        failure='CUDA_OOM' if 'OutOfMemoryError' in error else metric.get('failure_reason')
        failed=metric.get('failed_conditions') or [key for key,val in metric.get('conditions',{}).items() if not val]
        stage='DP_memory' if 'OutOfMemoryError' in error else ('time_budget' if not record['success'] and not failed and not error else ';'.join(failed))
        row=dict(cohort=cohort,task_id=record['task_id'],robot=record['task_id'].split('_')[0],method=method,seed=seed,
            success=bool(record['success']),first_valid_seconds=record.get('first_valid_seconds'),
            position_max_mm=metric.get('pos_err_mm',{}).get('max'),rotation_max_deg=metric.get('rot_err_deg',{}).get('max'),
            revolute_step_deg=metric.get('mjac_revolute_deg'),rail_step_mm=metric.get('mjac_prismatic_mm'),
            failed_conditions=';'.join(failed),failure_reason=failure,failure_stage=stage,
            self_colliding_states=metric.get('self_colliding_states'),environment_colliding_states=metric.get('env_colliding_states'),
            excluded_from_final=exclusion.get('excluded_from_final_comparison',False),metrics_sha256=sha256(run/'metrics.json'))
        rows.append(row);group[method].append(row)
    for method,part in group.items():
        successes=[r for r in part if r['success']];times=[r['first_valid_seconds'] for r in successes if r['first_valid_seconds'] is not None]
        summaries.append(dict(cohort=cohort,method=method,completed=len(part),planned_total=data['planned_runs'],
            successful=len(successes),success_rate_completed=len(successes)/len(part),
            median_first_valid_seconds_success_only=float(np.median(times)) if times else None,
            excluded_from_final=exclusion.get('excluded_from_final_comparison',False),complete=data['completed_runs']==data['planned_runs']))
if rows:
    with (OUT/'task_metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)
write_json(OUT/'summary.json',dict(cohorts=summaries,rows=len(rows),scope='nominal simulation; no pooled overall success rate',
    source_code_sha256=sha256(__file__),incomplete_cohorts_are_not_final=True))
urdf=Path('assets/assumption_robot/robot.urdf')
geometry_hashes={}
for link in ET.parse(urdf).getroot().findall('link'):
    mesh=link.find('collision/geometry/mesh')
    if mesh is not None:geometry_hashes[link.get('name')]={'file':Path(mesh.get('filename')).name,'sha256':sha256(mesh.get('filename'))}
write_json(OUT/'geometry_identity.json',dict(urdf_sha256=sha256(urdf),main_chain_meshes=geometry_hashes,
    nominal_scene='pre-existing V2 robot and uniform 0.59 m TCP; private placement matrices unchanged'))

# Join simulator measurements to the exact dense path, rather than borrowing
# collision results from another run or merely trusting its success flag.
base=ROOT/'validation/R12_W005';checks={}
if (base/'isaac/measurements.npz').exists() and (base/'fcl/validation.json').exists():
    with np.load(base/'dense/reference.npz') as data:reference_q=data['q'];reference_pose=data['poses']
    with np.load(base/'isaac/measurements.npz') as data:
        same_q=np.array_equal(reference_q,data['q']);same_ref=np.array_equal(reference_pose,data['reference'])
    with np.load(base/'self/audit.npz') as data:same_self=np.array_equal(reference_q,data['q'][22:])
    source=ROOT/'r12_mesh_paired/R12_W005/mesh_on/path.npz';dense=read_json(base/'dense/dense_validation.json')
    sim=read_json(base/'isaac/validation.json');vehicle=read_json(base/'vehicle/validation.json');self_check=read_json(base/'self/audit.json');fcl=read_json(base/'fcl/validation.json')
    reference_hash=sha256(base/'dense/reference.npz')
    checks=dict(task_id='R12_W005',reference_sha256=reference_hash,planned_path_sha256=sha256(source),
        dense_source_matches_plan=dense['source_sha256']==sha256(source),isaac_q_bitwise_equal=same_q,
        isaac_reference_bitwise_equal=same_ref,self_audit_q_bitwise_equal=same_self,
        vehicle_reference_matches=vehicle['reference_sha256']==reference_hash,
        fcl_reference_matches=fcl['results'][0]['reference_sha256']==reference_hash,
        dense_samples=len(reference_q),dense_position_max_mm=dense['position_max_mm'],dense_rotation_max_deg=dense['rotation_max_deg'],
        isaac_tcp_position_max_mm=sim['nominal_tcp_position_max_mm'],isaac_tcp_rotation_max_deg=sim['nominal_tcp_rotation_max_deg'],
        klampt_self_colliding_states=self_check['path_colliding_states'],klampt_vehicle_colliding_states=vehicle['colliding_states'],
        fcl_selected=fcl['results'][0],fcl_unfiltered_positive_control=fcl['results'][1],
        min_nonadjacent_self_mesh_clearance_m=self_check['path_min_mesh_distance_m'],
        geometry_omissions=['installed tool','physical rail','auxiliary linkage'],
        scope='same dense q; discrete triangle checks and kinematic Isaac replay; no physical dynamics or continuous safety certificate')
    for key in ['dense_source_matches_plan','isaac_q_bitwise_equal','isaac_reference_bitwise_equal','self_audit_q_bitwise_equal','vehicle_reference_matches','fcl_reference_matches']:
        if not checks[key]:raise AssertionError('Identity verification failed: '+key)
    write_json(OUT/'W005_validation.json',checks)

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
pilot=['r12_v2baseline','r12_streamed_dp','r12_tcp','r12_stable','r12_numeric_serial_seed0']
labels=['V2 frozen','Streamed DP','TCP residual','TCP + bounded SO(3)','Numeric continuation']
selected=[next((s for s in summaries if s['cohort']==name and s['complete']),None) for name in pilot]
if all(selected):
    fig,ax=plt.subplots(figsize=(8,4));values=[s['successful'] for s in selected]
    ax.barh(labels,values,color=['#78909c','#78909c','#90a4ae','#1565c0','#00897b']);ax.set_xlim(0,25.4)
    ax.set_xlabel('Successful paths / 24 (R12 exploratory seed 0; kinematics only)');ax.invert_yaxis()
    for i,v in enumerate(values):ax.text(v+.15,i,str(v),va='center')
    fig.tight_layout();fig.savefig(OUT/'pilot_success.png',dpi=180);fig.savefig(OUT/'pilot_success.pdf');plt.close(fig)
print(json.dumps({'rows':len(rows),'cohorts':summaries,'validation_identity_checked':bool(checks)},ensure_ascii=False))
