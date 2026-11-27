"""Finalize a diagnostic evaluation using an already identical uniform control.

Requires identical evaluation source/config/architecture and bitwise agreement
of both preceding uniform controls. Never labels reused data as a new replicate.
"""
import argparse,ast,csv,os
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256
p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--baseline',required=True)
p.add_argument('--log',required=True);p.add_argument('--finalize',action='store_true');a=p.parse_args()
run=Path(a.run);baseline=Path(a.baseline);c=read_json(run/'config.json');b=read_json(baseline/'config.json')
keys=['count','ks','steps','seed','refinement_batch_size','source_hash','urdf_sha256','dataset_sha256']
for key in keys:assert c[key]==b[key],key
assert read_json(Path(c['checkpoint_root'])/'weights_manifest.json')['network']==read_json(Path(b['checkpoint_root'])/'weights_manifest.json')['network']
for k in [1,10]:
    with np.load(run/f'uniform_pose_LM_K{k}.npz') as x,np.load(baseline/f'uniform_pose_LM_K{k}.npz') as y:
        assert x.files==y.files
        for key in x.files:assert np.array_equal(x[key],y[key],equal_nan=True),(k,key)
rows=[ast.literal_eval(line) for line in Path(a.log).read_text().splitlines() if line.startswith("{'method':")]
assert len(rows)==8,len(rows)
with np.load(run/'IKFlow_pose_LM_K175.npz') as archive:assert len(archive['q'])==175000
proof=dict(identical_configuration_keys=keys,bitwise_equal_controls=[1,10],same_network_architecture=True,
    original_uniform_source=str(baseline),reused_npz_sha256=sha256(baseline/'uniform_pose_LM_K175.npz'),
    original_evaluation_source_sha256=c['source_hash'],reason='same seeded implementation; avoid repeating an identical control',
    not_an_independent_replicate=True)
print(proof,flush=True)
if a.finalize:
    if (run/'metrics.json').exists():raise FileExistsError('Completed result must not be overwritten')
    control=next(r for r in read_json(baseline/'metrics.json')['results'] if r['method']=='uniform_pose_LM' and r['K']==175)
    rows.append(dict(control,reused_from=str(baseline)))
    os.link(baseline/'uniform_pose_LM_K175.npz',run/'uniform_pose_LM_K175.npz')
    write_json(run/'control_reuse.json',proof)
    write_json(run/'metrics.json',dict(status='EVALUATION_COMPLETE_WITH_REUSED_CONTROL',scope='evaluation executed, not model acceptance',
        results=rows,formal_eligible=False,timing_scope='shared GPU diagnostic timing; uniform K175 reused, not an independent timing run'))
    with (run/'metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=sorted(set().union(*(row.keys() for row in rows))),lineterminator='\n');writer.writeheader();writer.writerows(rows)
