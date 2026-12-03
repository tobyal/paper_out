"""Verify old source geometry, all 66 saved paths and the reused V2 model."""
import json
from pathlib import Path
from v42_common import *
old=json.loads((ROOT/'results/paper_collision_audit_private/fcl/audit.json').read_text());checks={}
def check(path,digest):
    path=Path(path);assert sha(path)==digest,str(path);checks[str(path.relative_to(ROOT))]=digest
check(ROOT/'assets/assumption_robot/robot.urdf',old['urdf_sha256'])
for r in old['robot_sources'].values():check(ROOT/r['source'],r['sha256'])
for r in old['vehicle_sources'].values():
    check(ROOT/r['source'],r['source_sha256']);check(ROOT/r['cache'],r['cache_sha256'])
    check(ROOT/r['visual_lod']['source'],r['visual_lod']['source_sha256'])
for r in cohort():check(ROOT/r['path'],r['sha256'])
v4=json.loads((ROOT/'results/aggregate/v4/verification.json').read_text())
check(ROOT/'checkpoints/abb_v2_capacity12_100k_seed0/best_weights.pkl',v4['used_weights_sha256'])
write(OUT/'geometry_source_verification.json',dict(status='PASSED',checked=len(checks),files=checks,
    scope='Original geometry/LOD, URDF, saved V4.1 cohort and V2 weights unchanged against previous saved hashes'))
print('VERIFIED',len(checks),'geometry, saved-path and model files',flush=True)
