import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.collision import attach_capsule_set
from industrial_cppflow.io import write_json

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--capsules',required=True);p.add_argument('--output-root',required=True);a=p.parse_args()
    import torch
    from jrl.config import DEVICE
    robot=attach_capsule_set(jrl_robot(a.urdf),a.capsules);lim=np.array(robot.actuated_joints_limits)
    q=np.r_[np.zeros((1,7)),np.random.default_rng(20261127).uniform(lim[:,0],lim[:,1],(100,7))]
    x=torch.tensor(q,device=DEVICE,dtype=torch.float32);distance=robot.self_collision_distances(x).cpu().numpy()
    proxy=(distance<0).any(1);mesh=np.array([robot.config_self_collides(row) for row in q])
    jac=robot.self_collision_distances_jacobian(x[1:3]).cpu().numpy();fd=np.zeros_like(jac)
    for j in range(7):
        d=torch.zeros_like(x[1:3]);d[:,j]=.001
        fd[:,:,j]=((robot.self_collision_distances(x[1:3]+d)-robot.self_collision_distances(x[1:3]-d))/.002).cpu().numpy()
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'audit.npz',q=q,proxy_collision=proxy,mesh_collision=mesh,distances=distance,jacobian=jac,finite_difference=fd)
    report={'sample_count':len(q),'proxy_colliding_states':int(proxy.sum()),'mesh_colliding_states':int(mesh.sum()),
        'false_positive_states':int((proxy&~mesh).sum()),'false_negative_states':int((~proxy&mesh).sum()),
        'zero_proxy_collision':bool(proxy[0]),'zero_mesh_collision':bool(mesh[0]),
        'capsule_count':len(robot.industrial_collision_manifest['entries']),'pair_count':robot.industrial_collision_manifest['pair_count'],
        'jacobian_fd_max_abs':float(abs(jac-fd).max()),'formal_eligible':False,
        'status':'REQUIRES_REFINEMENT' if (proxy&~mesh).any() else 'DEBUG_PASSED',
        'scope':'main-chain proxy vs independent Klampt source meshes, limited random sample; missing tool/rail/auxiliary mechanism'}
    write_json(out/'audit.json',report);print(report,flush=True)

if __name__=='__main__':main()
