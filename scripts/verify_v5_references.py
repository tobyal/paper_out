"""Verify the exact original-target -> densification -> Isaac measurement chain."""
import numpy as np
from industrial_cppflow.geometry import tool_poses,slerp,angular_distance
from v5_common import *

manifest=read(OUT/'final_selection.json');cache={};records=[]
def same_pose(a,b):
    assert a.shape==b.shape
    assert np.max(np.linalg.norm(a[:,:3]-b[:,:3],axis=1))<1e-10
    assert np.max(angular_distance(a[:,3:],b[:,3:]))<1e-7

def verify_path(path,task):
    path=Path(path)
    if str(path) in cache:return cache[str(path)]
    data=load(path);original=next(r for r in population() if r['task']==task);raw=load(ROOT/original['target'])
    assert sha(ROOT/original['target'])==original['target_sha256']
    for key in ['T_C_B0','T_F_TCP']:assert np.array_equal(data[key],raw[key])
    target=tool_poses(data['target'],data['T_F_TCP'])
    if path.parent.parent.name=='refinement':
        cfg=read(path.parent.parent.parent/'config.json');m=read(path.parent/'metrics.json')
        root=ROOT/cfg['source_root'];source=root/'validation'/task/'dense/reference.npz'
        prior=read(root/'selected.json')[task];reference=verify_reference(source,ROOT/prior['path'],task)
        assert sha(source)==m['source_reference_sha256'];same_pose(target,reference['nominal_tcp_target'])
    else:same_pose(target,tool_poses(raw['target'],raw['T_F_TCP']))
    cache[str(path)]=data;return data

def verify_reference(reference,path,task):
    data=verify_path(path,task);ref=load(reference);report=read(reference.parent/'dense_validation.json')
    assert report['source_sha256']==sha(path)
    target=tool_poses(data['target'],data['T_F_TCP']);expected=[];expected_q=[]
    source_q=data['q'].astype(np.float64) if report.get('interpolation_precision')=='float64' else data['q']
    for i,t in ref['sample_mapping']:
        i=int(i)
        expected.append(np.r_[target[i,:3]*(1-t)+target[i+1,:3]*t,slerp(target[i,3:],target[i+1,3:],t)])
        expected_q.append(source_q[i]*(1-t)+source_q[i+1]*t)
    same_pose(ref['nominal_tcp_target'],np.array(expected))
    expected_q=np.array(expected_q)
    if report.get('command_precision')=='float32':expected_q=expected_q.astype(np.float32)
    assert np.array_equal(ref['q'],expected_q)
    return ref

for row in manifest['selection']:
    ref=verify_reference(ROOT/row['dense_reference'],ROOT/row['path'],row['task']);measured=load(ROOT/row['measurements'])
    assert np.array_equal(ref['q'],measured['q']) and np.array_equal(ref['nominal_tcp_target'],measured['reference_tcp'])
    report=read((ROOT/row['measurements']).parent/'validation.json')
    assert report['reference_sha256']==sha(ROOT/row['dense_reference']) and report['measurement_sha256']==sha(ROOT/row['measurements'])
    assert np.max(np.linalg.norm(measured['measured_tcp'][:,:3]-measured['reference_tcp'][:,:3],axis=1))*1000<=.1
    assert np.rad2deg(angular_distance(measured['measured_tcp'][:,3:],measured['reference_tcp'][:,3:])).max()<=.1
    records.append(dict(task=row['task'],version=row['version'],states=len(ref['q']),reference_sha256=row['reference_sha256'],measurement_sha256=row['measurement_sha256']))
write(OUT/'reference_chain_verification.json',dict(status='PASSED',finalized=manifest['finalized'],tasks=len(records),states=sum(r['states'] for r in records),
    source_sha256=sha(__file__),checks='Original process TCP, unchanged tool/base, recursive source target interpolation, exact dense commanded q, exact simulator TCP reference, measured errors',records=records))
print('REFERENCE CHAINS PASSED',len(records),sum(r['states'] for r in records),flush=True)
