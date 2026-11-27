"""Controlled latent/sign inference diagnostic on the fixed heldout FK split."""
import argparse,time
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed
from jrl.math_utils import quaternion_to_rotation_matrix,rotation_matrix_to_quaternion
from industrial_cppflow.learning import load_solver,refine_pose
from industrial_cppflow.evaluation import candidate_pose_errors
from industrial_cppflow.io import write_json,sha256

p=argparse.ArgumentParser();p.add_argument('--checkpoint-root',required=True);p.add_argument('--output-root',required=True)
p.add_argument('--count',type=int,default=1000);p.add_argument('--k',type=int,default=10);a=p.parse_args()
out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
if (out/'metrics.json').exists():raise FileExistsError(out)
set_seed(20261128);solver=load_solver('assets/assumption_robot/robot.urdf',a.checkpoint_root);robot=solver.robot
with np.load(Path(a.checkpoint_root)/'dataset.npz') as data:target=data['y_test'][:a.count]
T=torch.tensor(np.repeat(target,a.k,axis=0),device=DEVICE);limits=np.asarray(robot.actuated_joints_limits)
normal=torch.randn((len(T),solver.network_width),device=DEVICE);uniform=torch.rand_like(normal)*2-1
rows=[]
with torch.inference_mode():
    for name in ['gaussian','uniform','gaussian_reencoded_quaternion','gaussian_negative_quaternion']:
        condition=T.clone()
        if 'reencoded' in name:condition[:,3:]=rotation_matrix_to_quaternion(quaternion_to_rotation_matrix(T[:,3:]))
        if 'negative' in name:condition[:,3:]*=-1
        z=uniform if name=='uniform' else normal
        q=torch.cat([solver.generate_ik_solutions(condition[i:i+1024],latent=z[i:i+1024],clamp_to_joint_limits=False)
            for i in range(0,len(T),1024)])
        for refined in [False,True]:
            start=time.perf_counter()
            x=torch.cat([refine_pose(robot,q[i:i+1024].clone(),T[i:i+1024],15) for i in range(0,len(T),1024)]) if refined else q
            Q=x.cpu().numpy();fk,pos,rot,finite=candidate_pose_errors(robot,Q,T.cpu().numpy())
            valid=finite&(pos<=.1)&(rot<=.1)&((Q>=limits[:,0])&(Q<=limits[:,1])).all(1)
            row=dict(sampling=name,refined=refined,k=a.k,targets=len(target),valid_candidates=int(valid.sum()),
                quaternion_condition_changed_rows=int(((condition[:,3:]-T[:,3:]).abs().max(1).values>.01).sum()),
                solved_targets=int(valid.reshape(-1,a.k).any(1).sum()),invalid_candidates=int((~finite).sum()),
                finite_position_mean_mm=float(pos[finite].mean()),finite_rotation_mean_deg=float(rot[finite].mean()),
                rotation_median_deg=float(np.median(rot)),seconds=time.perf_counter()-start)
            rows.append(row);print(row,flush=True)
            np.savez_compressed(out/(name+('_LM' if refined else '_raw')+'.npz'),q=Q,pos=pos,rot=rot,valid=valid)
        write_json(out/'metrics.json',dict(weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'),
            dataset_sha256=sha256(Path(a.checkpoint_root)/'dataset.npz'),source_sha256=sha256(__file__),rows=rows,
            all_failures_in_denominator=True,scope='heldout uniform-joint FK, not industrial trajectory success'))
