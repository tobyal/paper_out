"""Join independent geometry and same-input simulator evidence for the paper."""
from pathlib import Path
import csv
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256
from industrial_cppflow.geometry import tool_poses,angular_distance


def save_csv(path,rows):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');writer.writeheader();writer.writerows(rows)


def main():
    root=Path('results/v4');out=Path('results/aggregate/v4');out.mkdir(parents=True,exist_ok=True)
    for name,total in [('optimization_flange',48),('optimization_tcp',48),('optimization_improved',48),('confirmation_all162',162),
                       ('numeric_mesh_smoke',2),('numeric_r12_remaining',22),('cross_station_flow',18),('cross_station_numeric',9)]:
        ledger=read_json(root/name/'ledger.json');assert ledger['completed_runs']==ledger['planned_runs']==total,name
    comparisons=[]
    for robot in ['R12','R11','R21','R22']:
        audit=read_json(root/'independent_fcl'/robot/'validation.json');assert audit['status']=='COMPLETED'
        indexed={}
        for row in audit['results']:
            key=row['reference_sha256'];counts=(row['sample_count'],row['self_colliding_states'],row['environment_colliding_states'])
            if key in indexed:assert indexed[key]==counts
            indexed[key]=counts
        for cohort in ['numeric_mesh_smoke','numeric_r12_remaining','cross_station_flow','cross_station_numeric']:
            for file in sorted((root/cohort).glob(robot+'_W*/mesh_*/path.npz')):
                metric=read_json(file.parent/'metrics.json');n,sc,ec=indexed[sha256(file)]
                same=(n,sc,ec)==(len(metric['per_sample_pos_err_mm']),metric['self_colliding_states'],metric['env_colliding_states'])
                comparisons.append(dict(cohort=cohort,task_id=metric['task_id'],variant=file.parent.name,success=metric['success'],
                    samples=n,klampt_self=metric['self_colliding_states'],klampt_environment=metric['env_colliding_states'],
                    fcl_self=sc,fcl_environment=ec,counts_agree=same,path_sha256=sha256(file)))
    assert len(comparisons)==51 and all(r['counts_agree'] for r in comparisons)
    save_csv(out/'independent_geometry.csv',comparisons)
    cases=[('V3 reused','R12_W005',Path('results/v3/validation/R12_W005'),Path('results/v3/r12_mesh_paired/R12_W005/mesh_on/path.npz'),0),
           ('V3 reused','R12_W014',Path('results/v3/validation/R12_W014'),Path('results/v3/r12_mesh_paired/R12_W014/mesh_on/path.npz'),0),
           ('V4.1','R11_W002',root/'validation/R11_W002',root/'cross_station_flow/R11_W002/mesh_on/path.npz',1),
           ('V4.1','R22_W024',root/'validation/R22_W024',root/'cross_station_flow/R22_W024/mesh_on/path.npz',1)]
    sims=[];curves={}
    for generation,task,folder,source,seed in cases:
        dense=read_json(folder/'dense/dense_validation.json');sim=read_json(folder/'isaac/validation.json');fcl=read_json(folder/'fcl/validation.json')
        ref_path=folder/'dense/reference.npz';measured_path=folder/'isaac/measurements.npz'
        assert dense['source_sha256']==sha256(source)
        assert dense['pose_status']==sim['nominal_tcp_pose_status']=='PASSED'
        assert fcl['status']=='COMPLETED'
        matched=[r for r in fcl['results'] if r['reference_sha256']==sha256(ref_path)]
        assert len(matched)==1
        geom=matched[0]
        assert geom['self_colliding_states']==geom['environment_colliding_states']==0
        with np.load(ref_path) as data:ref={key:data[key] for key in data.files}
        with np.load(measured_path) as data:measured={key:data[key] for key in data.files}
        assert np.array_equal(ref['q'],measured['q']) and np.array_equal(ref['poses'],measured['reference'])
        assert len(ref['q'])==geom['sample_count']==sim['sample_count']
        actual=tool_poses(measured['actual'],ref['T_F_TCP']);target=ref['nominal_tcp_target']
        pos=np.linalg.norm(actual[:,:3]-target[:,:3],axis=1)*1000
        rot=np.rad2deg(angular_distance(actual[:,3:],target[:,3:]))
        assert np.isclose(pos.max(),sim['nominal_tcp_position_max_mm'],atol=1e-6)
        assert np.isclose(rot.max(),sim['nominal_tcp_rotation_max_deg'],atol=1e-6)
        assert pos.max()<=.1 and rot.max()<=.1
        curves[task]=(generation,pos,rot)
        sims.append(dict(generation=generation,task_id=task,seed=seed,original_samples=dense['original_samples'],dense_samples=len(ref['q']),
            dense_fk_position_max_mm=dense['position_max_mm'],dense_fk_rotation_max_deg=dense['rotation_max_deg'],
            isaac_tcp_position_max_mm=float(pos.max()),isaac_tcp_rotation_max_deg=float(rot.max()),
            fcl_self=0,fcl_environment=0,input_q_bitwise_equal=True,source_path_sha256=sha256(source),
            dense_reference_sha256=sha256(ref_path),simulator_measurements_sha256=sha256(measured_path),
            joint_record_role='commanded q, not sensed articulation joint readback'))
    save_csv(out/'simulation_results.csv',sims)
    checkpoint=Path('checkpoints/abb_v2_capacity12_100k_seed0');weights=sha256(checkpoint/'best_weights.pkl')
    assert weights==read_json(checkpoint/'weights_manifest.json')['weights_sha256']
    write_json(out/'verification.json',dict(status='PASSED',new_collision_outputs=51,all_independent_collision_counts_agree=True,
        simulated_paths=4,new_simulated_paths=2,simulations=sims,used_weights_sha256=weights,
        scope='Nominal kinematic playback and discrete surface intersections; no physical tracking or complete-station safety claim'))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,2,figsize=(10,3.8))
    for task,(generation,pos,rot) in curves.items():
        x=np.linspace(0,1,len(pos));label=task+' ('+generation+')'
        axes[0].plot(x,pos,label=label,linewidth=1);axes[1].plot(x,rot,label=label,linewidth=1)
    for ax in axes:ax.axhline(.1,color='k',ls=':',linewidth=1);ax.set_xlabel('Normalized dense sample index')
    axes[0].set_ylabel('Isaac TCP position error (mm)');axes[1].set_ylabel('Isaac TCP rotation error (deg)')
    axes[0].legend(fontsize=7);fig.suptitle('Same commanded joint paths; independently measured USD flange poses')
    fig.tight_layout();fig.savefig(out/'simulation_errors.png',dpi=200);fig.savefig(out/'simulation_errors.pdf');plt.close(fig)
    print('VERIFIED',len(comparisons),'new mesh outputs and',len(sims),'same-input simulations',flush=True)


if __name__=='__main__':main()
