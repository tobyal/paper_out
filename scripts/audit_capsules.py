import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json
from industrial_cppflow.robot import jrl_robot


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--capsules',required=True);p.add_argument('--output-root',required=True)
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    import torch
    from jrl.config import DEVICE
    c=read_json(a.capsules);caps={k:None if v is None else torch.tensor(v,device=DEVICE) for k,v in c['capsules'].items()}
    robot=jrl_robot(a.urdf,caps);lim=np.array(robot.actuated_joints_limits)
    rng=np.random.default_rng(20261127);q=np.r_[np.zeros((1,7)),rng.uniform(lim[:,0],lim[:,1],(1000,7))]
    Q=torch.tensor(q,dtype=torch.float32,device=DEVICE);d=robot.self_collision_distances(Q).cpu().numpy()
    names=list(c['capsules']);pairs=[[names[i],names[j]] for i,j in zip(robot._collision_idx0.cpu().numpy(),robot._collision_idx1.cpu().numpy())]
    # Compare the official JRL differentiable distance Jacobian with finite differences.
    x=Q[1:4];jac=robot.self_collision_distances_jacobian(x).cpu().numpy();fd=np.zeros_like(jac)
    eps=1e-3
    for j in range(7):
        delta=torch.zeros_like(x);delta[:,j]=eps
        fd[:,:,j]=((robot.self_collision_distances(x+delta)-robot.self_collision_distances(x-delta))/(2*eps)).cpu().numpy()
    np.savez_compressed(out/'audit.npz',q=q,distances=d,jacobian=jac,finite_difference=fd)
    write_json(out/'audit.json',{'scope':'conservative enclosing capsule debug audit; not physical collision certification',
        'pairs':pairs,'pair_count':len(pairs),'sample_count':len(q),'zero_distances_m':d[0].tolist(),
        'colliding_states':int((d<0).any(1).sum()),'pair_collision_counts':(d<0).sum(0).tolist(),
        'jacobian_fd_max_abs':float(np.max(np.abs(jac-fd))),
        'gradient_status':'PASSED' if np.max(np.abs(jac-fd))<.02 else 'FAILED',
        'formal_eligible':False})
    print((out/'audit.json').read_text())

if __name__=='__main__':main()
