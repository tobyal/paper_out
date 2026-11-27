"""Separate genuine generated joint violations from float32 clamp roundoff."""
import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.io import write_json,sha256
p=argparse.ArgumentParser();p.add_argument('--files',nargs='+',required=True);p.add_argument('--output',required=True);a=p.parse_args()
robot=SerialRobot('assets/assumption_robot/robot.urdf');limits=robot.limits;rows=[]
for file in a.files:
    with np.load(file) as data:
        q=data['q'];pos=data['pos_err_mm'];rot=data['rot_err_deg']
    finite=np.isfinite(q).all(1)
    overshoot=np.maximum(np.maximum(limits[:,0]-q,q-limits[:,1]),0);bad=(overshoot>0).any(1)|~finite
    tiny=bad&(overshoot.max(1)<=1e-6);pose=(pos<=.1)&(rot<=.1)
    row=dict(file=str(file),sha256=sha256(file),candidates=len(q),violation_states=int(bad.sum()),
        tiny_roundoff_states=int(tiny.sum()),pose_valid_rejected_only_roundoff=int((pose&tiny).sum()),
        pose_valid_states=int(pose.sum()),joint_names=robot.names,
        invalid_candidates=int((~finite).sum()),per_joint_violations=(overshoot>0).sum(0).tolist(),per_joint_max_overshoot_finite=overshoot[finite].max(0).tolist(),
        rail_std_finite=float(q[finite,0].std()))
    rows.append(row);print(row,flush=True)
write_json(a.output,dict(rows=rows,scope='diagnostic only; acceptance thresholds unchanged',source_sha256=sha256(__file__)))
