"""Freeze a fresh confirmation set after the original test became diagnostic."""
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.io import write_json,sha256
out=Path('results/v3/fresh_fk_confirmation_20261129.npz')
if out.exists():raise FileExistsError('Never regenerate or replace a frozen confirmation split')
robot=jrl_robot('assets/assumption_robot/robot.urdf');limits=np.asarray(robot.actuated_joints_limits)
rng=np.random.default_rng(20261129);q=rng.uniform(limits[:,0]+1e-5,limits[:,1]-1e-5,size=(1000,7)).astype('float32')
with torch.inference_mode():y=robot.forward_kinematics(torch.tensor(q,device=DEVICE)).cpu().numpy()
np.savez_compressed(out,q_test=q,y_test=y)
write_json(out.with_suffix('.json'),dict(sha256=sha256(out),seed=20261129,count=1000,
    source='uniform joint sampling and pinned JRL FK; independent Klampt evaluation',
    reason='original test used to diagnose auxiliary-loss joint-bound failures; this fresh split reserved for confirmation',
    urdf_sha256=sha256('assets/assumption_robot/robot.urdf'),source_sha256=sha256(__file__)))
print('FROZEN_CONFIRMATION_SPLIT',sha256(out))
