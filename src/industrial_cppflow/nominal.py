"""Explicit industrial nominal frames and planner input contract (m, wxyz)."""
from pathlib import Path
import numpy as np
from .geometry import flange_targets, matrix_pose
from .io import read_json, write_json, sha256


def external_series(values, n):
    values=np.asarray(values,float)
    if values.ndim==0:values=np.full(n,float(values))
    if values.shape!=(n,) or not np.isfinite(values).all():
        raise ValueError('external_axis_m must be finite scalar or one value per pose')
    return values


def prepare_task(processed_root, task_id, station_config, output_root, tool_length_m=0.):
    root=Path(processed_root);station=read_json(station_config)
    if tool_length_m not in station['tool_length_sensitivity_m']:
        raise ValueError('Tool offset must be a preregistered station-wide sensitivity value')
    meta=read_json(root/'tasks'/task_id/'metadata.json');robot=meta['robot_id']
    source=root/'tasks'/task_id/'path.npz';T_C_B0=np.eye(4)
    T_C_B0[:3,:3]=station['base_rotation'];T_C_B0[:3,3]=station['base_translation_m'][robot]
    T_C_O=np.asarray(station['T_C_O']);T_F_TCP=np.eye(4);T_F_TCP[2,3]=tool_length_m
    for t in (T_C_B0,T_C_O,T_F_TCP):matrix_pose(t)
    limits=read_json(root/'manifest.json')['robots'][robot]['observed_external_range_m']
    with np.load(source) as raw:
        poses=raw['poses'];external=external_series(raw['external_axis_m'],len(poses))
        target=flange_targets(poses,T_C_B0,T_C_O,T_F_TCP)
        out=Path(output_root);out.mkdir(parents=True,exist_ok=True)
        np.savez_compressed(out/'target.npz',target=target,source_poses=poses,
            external_axis_m=external,rail_limits_m=limits,T_C_B0=T_C_B0,T_C_O=T_C_O,T_F_TCP=T_F_TCP,
            scope='industrial_nominal',task_id=task_id,sample_mapping=raw['sample_mapping'],
            original_sample_indices=raw['original_sample_indices'])
    provenance=dict(meta,scope='Industrial Nominal Simulation',path_kind='flange_proxy' if tool_length_m==0 else 'nominal_tcp_offset_sensitivity',
        world_path_status='NOMINAL_TRANSFORM_APPLIED',blocker=None,tool_length_m=tool_length_m,
        source_npz_sha256=sha256(source),station_config_sha256=sha256(station_config),
        code_sha256=sha256(__file__),target_sha256=sha256(out/'target.npz'),
        T_C_B0=T_C_B0.tolist(),T_C_O=T_C_O.tolist(),T_F_TCP=T_F_TCP.tolist(),
        rail_limits_m=limits,assumptions=station['assumptions'],verified_industrial_eligible=False)
    write_json(out/'provenance.json',provenance)
    return out/'target.npz'
