"""Audit official first-round latent pools before/after task-domain clamping."""
import argparse
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed
from industrial_cppflow.learning import load_solver
from industrial_cppflow.upstream_adapter import make_sampler
from industrial_cppflow.evaluation import candidate_pose_errors
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.io import write_json,read_json,sha256


def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint-root',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--k',type=int,default=175)
    p.add_argument('--seed',type=int,default=1);a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    identity=dict(vars(a),source_sha256=sha256(__file__),weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'))
    if (out/'manifest.json').exists():assert read_json(out/'manifest.json')==identity
    write_json(out/'manifest.json',identity)
    set_seed(a.seed);solver=load_solver('assets/assumption_robot/robot.urdf',a.checkpoint_root);robot=solver.robot
    cpu_rng=torch.get_rng_state();gpu_rng=torch.cuda.get_rng_state_all();rows=[]
    for target_path in sorted(Path('results/industrial_nominal/targets/tool_offset_0.59').glob('R12_W*/target.npz')):
        task=target_path.parent.name;task_out=out/task;task_out.mkdir(exist_ok=True)
        if (task_out/'metrics.json').exists():rows.append(read_json(task_out/'metrics.json'));continue
        with np.load(target_path) as data:target=data['target'];tool=data['T_F_TCP'];rail=data['rail_limits_m']
        robot._actuated_joint_limits=list(robot.actuated_joints_limits);robot._actuated_joint_limits[0]=tuple(rail)
        limits=np.asarray(robot.actuated_joints_limits);T=torch.as_tensor(target,dtype=torch.float32,device=DEVICE);n=len(T)
        torch.set_rng_state(cpu_rng);torch.cuda.set_rng_state_all(gpu_rng)
        sampler=make_sampler(solver,a.k,50);latent=sampler._sample_latents(a.k,n)
        raw=torch.stack(sampler._get_k_ikflow_qpaths(T,latent,a.k,clamp_to_joint_limits=False))
        clamped=robot.clamp_to_joint_limits(raw.reshape(-1,7).clone()).reshape(a.k,n,7)
        Q=raw.cpu().numpy();C=clamped.cpu().numpy()
        outside=(Q<limits[:,0])|(Q>limits[:,1]);domain_ok=~outside.any(2)
        errors={};repeated=np.tile(target,(a.k,1));tcp_target=tool_poses(repeated,tool)
        for name,q in [('raw',Q),('clamped',C)]:
            fk,pos,rot,finite=candidate_pose_errors(robot,q.reshape(-1,7),repeated)
            tcp=tool_poses(fk,tool);tcp_pos=np.linalg.norm(tcp[:,:3]-tcp_target[:,:3],axis=1)*1000
            errors[name+'_tcp_position_mean_mm']=float(tcp_pos.mean())
            errors[name+'_rotation_mean_deg']=float(rot.mean())
        record=dict(task_id=task,k=a.k,waypoints=n,candidates=a.k*n,
            rail_outside_count=int(outside[:,:,0].sum()),other_joint_outside_count=int(outside[:,:,1:].any(2).sum()),
            in_domain_candidates=int(domain_ok.sum()),timesteps_without_in_domain_candidates=int((~domain_ok.any(0)).sum()),
            entire_candidate_paths_in_domain=int(domain_ok.all(1).sum()),
            raw_mean_rail_std_m=float(Q[:,:,0].std(0).mean()),clamped_mean_rail_std_m=float(C[:,:,0].std(0).mean()),
            exact_bound_clamp_fraction=float(np.isclose(C[:,:,0],limits[0,0],rtol=0,atol=1e-6).mean()+np.isclose(C[:,:,0],limits[0,1],rtol=0,atol=1e-6).mean()),
            target_sha256=sha256(target_path),**errors)
        np.savez_compressed(task_out/'candidates.npz',raw=Q,clamped=C,target=target)
        write_json(task_out/'metrics.json',record);rows.append(record);print(record,flush=True)
    write_json(out/'metrics.json',dict(results=rows,scope='Same official first-round path-correlated latents, diagnostic only; no additional model tuning'))


if __name__=='__main__':main()
