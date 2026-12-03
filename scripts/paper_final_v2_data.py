"""Read and audit the existing assigned RAPID reference paths; no planning."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
from industrial_cppflow.rapid import rapid
from industrial_cppflow.geometry import angular_distance

EXPECTED={'R11':57,'R12':24,'R21':57,'R22':24}
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def load_assigned_references():
    source_hashes={}
    def read(path):
        source_hashes[path.relative_to(ROOT).as_posix()]=sha(path)
        return json.loads(path.read_text())
    manifest=read(ROOT/'data/processed/manifest.json')
    station=read(ROOT/'configs/assumption/station_nominal_v2.json')
    T=np.array(station['T_C_O']);parsed={}
    for name,digest in manifest['input']['source_hashes'].items():
        matches=list((ROOT/'data/raw').rglob(name));assert len(matches)==1
        source=matches[0];assert sha(source)==digest
        source_hashes[source.relative_to(ROOT).as_posix()]=digest
        parsed[name]=rapid(source)
    counts=Counter(t['robot_id'] for t in manifest['tasks']);assert dict(counts)==EXPECTED
    curves=[];audit=[]
    for t in manifest['tasks']:
        p=parsed[t['source_file']];window=next(w for w in p['on_off_windows'] if w['index']==t['window_index'])
        assert not window['non_displ']
        moves=[m for m in p['path'] if window['start_line']<=m['line']<=window['end_line']]
        assert [m['line'] for m in moves]==t['source_lines']
        targets={r['name']:r for r in p['targets']}
        raw=np.array([targets[m['target']]['xyz']+targets[m['target']]['quaternion_wxyz'] for m in moves],float)
        raw[:,:3]*=.001
        path=ROOT/'data/processed'/t['npz'];source_hashes[path.relative_to(ROOT).as_posix()]=sha(path)
        with np.load(path) as d:
            assert np.array_equal(raw,d['raw_poses']),t['task_id']
            poses=d['poses'];indices=d['original_sample_indices'];mapping=d['sample_mapping']
            assert np.allclose(poses[indices,:3],raw[:,:3],atol=1e-13,rtol=0)
            a=mapping[:,0].astype(int);b=mapping[:,1].astype(int);u=mapping[:,2,None]
            expected=(1-u)*raw[a,:3]+u*raw[b,:3]
            assert np.allclose(poses[:,:3],expected,atol=1e-13,rtol=0)
            assert np.linalg.norm(np.diff(poses[:,:3],axis=0),axis=1).max()<=.005+1e-10
            assert angular_distance(poses[:-1,3:],poses[1:,3:]).max()<=np.deg2rad(2)+1e-10
            xyz=poses[:,:3]@T[:3,:3].T+T[:3,3]
            curves.append(dict(task_id=t['task_id'],robot_id=t['robot_id'],xyz=xyz))
            audit.append(dict(task_id=t['task_id'],robot_id=t['robot_id'],source_file=t['source_file'],
                source_line_range=[moves[0]['line'],moves[-1]['line']],raw_waypoints=len(raw),sampled_points=len(poses),
                common_C_positions_sha256=hashlib.sha256(xyz.tobytes()).hexdigest()))
    report=dict(status='PASSED',counts=dict(counts),total_paths=len(curves),sources=source_hashes,
        assignment='Existing program-file/processed-task robot IDs, not a newly optimized allocation',
        coordinate_frame='Common CAD C; p_C = R_C_O p_O + t_C_O; same existing nominal T_C_O for all tasks',
        T_C_O=T.tolist(),position_step_mm=5,orientation_step_deg=2,
        excluded_mixed_windows=[t['task_id'] for t in manifest['excluded']],tasks=audit)
    return curves,report

if __name__=='__main__':
    curves,report=load_assigned_references()
    for robot in EXPECTED:
        cloud=np.concatenate([c['xyz'] for c in curves if c['robot_id']==robot])
        print(robot,report['counts'][robot],'bounds_C_m',cloud.min(0).tolist(),cloud.max(0).tolist())
    print('AUDIT',report['status'],'sources',len(report['sources']),'excluded',report['excluded_mixed_windows'])
