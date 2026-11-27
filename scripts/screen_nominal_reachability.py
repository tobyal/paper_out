"""Bounded numerical multistart screen; failure is not an infeasibility proof.

All original windows share the declared station transform. Three sampled poses
per window screen reachability only; full-path metrics require a planner run.
"""
import argparse,csv,time
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.learning import refine_pose
from industrial_cppflow.geometry import angular_distance
from industrial_cppflow.io import write_json,sha256
from industrial_cppflow.upstream_adapter import industrial_semantics

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True)
    p.add_argument('--targets-root',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--k',type=int,default=128);p.add_argument('--steps',type=int,default=60)
    a=p.parse_args();set_seed(0);robot=jrl_robot(a.urdf);limits=np.asarray(robot.actuated_joints_limits)
    records=[];saved={};started=time.perf_counter()
    with industrial_semantics('kinematics_debug'),torch.inference_mode():
        for source in sorted(Path(a.targets_root).glob('*/target.npz')):
            with np.load(source) as data:
                indices=np.unique([0,len(data['target'])//2,len(data['target'])-1]);target=data['target'][indices]
                limits[0]=data['rail_limits_m'];robot._actuated_joint_limits=[tuple(row) for row in limits]
            lim=torch.tensor(limits,device=DEVICE,dtype=torch.float32);n=len(target)
            T=torch.tensor(target,device=DEVICE,dtype=torch.float32).repeat(a.k,1)
            q=lim[:,0]+torch.rand(a.k*n,7,device=DEVICE)*(lim[:,1]-lim[:,0])
            q=refine_pose(robot,q,T,a.steps);qn=q.cpu().numpy()
            actual=robot.forward_kinematics_klampt(qn)
            pos=np.linalg.norm(actual[:,:3]-T.cpu().numpy()[:,:3],axis=1).reshape(a.k,n)*1000
            rot=np.rad2deg(angular_distance(actual[:,3:],T.cpu().numpy()[:,3:])).reshape(a.k,n)
            cost=np.maximum(pos/.1,rot/.1);best=cost.argmin(0)
            valid=(cost<=1)&~((qn<limits[:,0])|(qn>limits[:,1])).any(1).reshape(a.k,n)
            row={'task_id':source.parent.name,'tested_poses':n,'reachable_pose_count':int(valid.any(0).sum()),
                'all_screened_poses_reached':bool(valid.any(0).all()),
                'best_position_max_mm':float(pos[best,np.arange(n)].max()),
                'best_rotation_max_deg':float(rot[best,np.arange(n)].max()),'target_sha256':sha256(source)}
            saved[source.parent.name]=qn.reshape(a.k,n,7)[best,np.arange(n)]
            records.append(row);print(row,flush=True)
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    with (out/'screen.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
    np.savez_compressed(out/'best_screen_q.npz',**saved)
    write_json(out/'screen.json',{'scope':'industrial_nominal; kinematics-only numerical screen, not CppFlow',
        'k':a.k,'steps':a.steps,'elapsed_s':time.perf_counter()-started,'source_sha256':sha256(__file__),
        'interpretation':'Failures are finite-budget numerical failures, not mathematical unreachable certificates. No whole-path/continuity/collision claim.',
        'tasks':records})

if __name__=='__main__':main()
