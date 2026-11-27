"""Paired CppFlow experiment: identical refined flow pool, mesh masks on/off.

Retains official IKFlow, bottleneck DP and alternating LM. Adds TCP candidate
refinement and discrete source-mesh rejection; does not claim collision gradients.
Every R12 task is attempted. Geometry initialization is timed separately.
"""
import argparse,time,hashlib
from pathlib import Path
import numpy as np
import torch
from jrl.config import DEVICE
from jrl.utils import set_seed
from cppflow.data_types import Problem,Constraints
from cppflow.optimization import run_lm_optimization
from industrial_cppflow.learning import load_solver,refine_pose
from industrial_cppflow.upstream_adapter import industrial_semantics,physical_dp,make_sampler
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.mesh_scene import MeshScene
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.evaluation import evaluate_path,candidate_pose_errors
from industrial_cppflow.io import read_json,write_json,sha256


def main():
    p=argparse.ArgumentParser();p.add_argument('--checkpoint-root',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--targets-root',default='results/industrial_nominal/targets/tool_offset_0.59')
    p.add_argument('--tasks',nargs='+');p.add_argument('--k',type=int,default=64);p.add_argument('--refine-steps',type=int,default=40)
    p.add_argument('--budget',type=float,default=50);p.add_argument('--seed',type=int,default=0);p.add_argument('--resume',action='store_true')
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    paths=sorted(Path(a.targets_root).glob('R12_W*/target.npz'))
    if a.tasks:paths=[path for path in paths if path.parent.name in a.tasks]
    identity=dict(vars(a),weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'),
        targets={path.parent.name:sha256(path) for path in paths},source_sha256=sha256(__file__),
        modules={name:sha256(Path(__file__).resolve().parents[1]/'src/industrial_cppflow'/name) for name in
                 ['mesh_scene.py','tcp_optimization.py','upstream_adapter.py','robot.py','learning.py','evaluation.py']})
    identity.pop('resume')
    if (out/'manifest.json').exists() and read_json(out/'manifest.json')!=identity:raise ValueError('identity mismatch')
    write_json(out/'manifest.json',identity)
    set_seed(a.seed);solver=load_solver('assets/assumption_robot/robot.urdf',a.checkpoint_root);robot=solver.robot
    with np.load(paths[0]) as archive:base=archive['T_C_B0']
    scene=MeshScene(robot,base);warm=time.perf_counter();scene.state(np.mean(robot.actuated_joints_limits,axis=1),details=True)
    write_json(out/'scene.json',dict(scope=scene.scope,sources=scene.sources,load_seconds=scene.load_seconds,
        bvh_warmup_seconds=time.perf_counter()-warm,initialization_excluded_from_online_budget=True))
    rows=[]
    for path in paths:
        root=out/path.parent.name
        if a.resume and (root/'completed.json').exists():
            rows.extend(read_json(root/'completed.json'));continue
        if (root/'candidates.npz').exists():raise FileExistsError('Incomplete run preserved; use a fresh output root')
        root.mkdir(parents=True,exist_ok=True);set_seed(a.seed)
        with np.load(path) as archive:data={key:archive[key] for key in archive.files}
        assert np.array_equal(data['T_C_B0'],base)
        robot._actuated_joint_limits=list(robot.actuated_joints_limits);robot._actuated_joint_limits[0]=tuple(data['rail_limits_m'])
        limits=np.asarray(robot.actuated_joints_limits);target=data['target'];n=len(target);tool=data['T_F_TCP'];tcp_target=tool_poses(target,tool)
        T=torch.tensor(target,device=DEVICE,dtype=torch.float32)
        problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,path.parent.name,'industrial_nominal',[],[],[],[])
        sampler=make_sampler(solver,a.k,a.budget);torch.cuda.synchronize();started=time.perf_counter()
        with industrial_semantics('kinematics_debug',lm_damping=.001):
            latent=sampler._sample_latents(a.k,n)
            q=torch.stack(sampler._get_k_ikflow_qpaths(T,latent,a.k))
            with tcp_frame(robot,problem,tool):
                q=refine_pose(robot,q.reshape(-1,7),problem.target_path.repeat(a.k,1),a.refine_steps).reshape(a.k,n,7)
        torch.cuda.synchronize();pool_seconds=time.perf_counter()-started;Q=q.cpu().numpy()
        # Independent Klampt/TCP errors for eligibility; invalids remain failures.
        qflat=Q.reshape(-1,7);fk,pos,rot,finite=candidate_pose_errors(robot,qflat,np.tile(target,(a.k,1)))
        good=finite.copy();tcp_pos=np.full(len(qflat),np.inf)
        tcp_pos[good]=np.linalg.norm(tool_poses(fk[good],tool)[:,:3]-np.tile(tcp_target,(a.k,1))[good,:3],axis=1)*1000
        eligible=(finite&(tcp_pos<=.1)&(rot<=.1)&((qflat>=limits[:,0])&(qflat<=limits[:,1])).all(1)).reshape(a.k,n)
        pool_seconds=time.perf_counter()-started
        mask_start=time.perf_counter();sc=np.ones((a.k,n),bool);ec=sc.copy()
        for i,j in np.argwhere(eligible):sc[i,j],ec[i,j],_=scene.state(Q[i,j])
        mask_seconds=time.perf_counter()-mask_start
        np.savez_compressed(root/'candidates.npz',q=Q,pose_eligible=eligible,self_collision=sc,environment_collision=ec)
        write_json(root/'candidate_summary.json',dict(k=a.k,n=n,eligible_nodes=int(eligible.sum()),
            self_colliding_eligible_nodes=int((eligible&sc).sum()),environment_colliding_eligible_nodes=int((eligible&ec).sum()),
            timesteps_without_pose_candidate=int((~eligible.any(0)).sum()),
            timesteps_without_free_candidate=int((~(eligible&~sc&~ec).any(0)).sum()),pool_seconds=pool_seconds,mask_seconds=mask_seconds))
        pair=[]
        for enabled in [False,True]:
            name='mesh_on' if enabled else 'mesh_off';run=root/name;run.mkdir(exist_ok=True)
            online_start=time.perf_counter();pre_cost=pool_seconds+(mask_seconds if enabled else 0.)
            accepted=[];trace=[];selected=None
            def observe(x,stage):
                nonlocal selected
                selected=x.detach().cpu().numpy().copy();actual=robot.forward_kinematics_klampt(selected)
                metric=evaluate_path(selected,tcp_target,tool_poses(actual,tool),limits,scene='kinematics_debug')
                kinematic=metric['success'];collision=False
                if kinematic and enabled:
                    self_mask,env_mask=scene.path(selected);collision=bool((self_mask|env_mask).any())
                elapsed=pre_cost+time.perf_counter()-online_start
                success=kinematic and not collision
                trace.append(dict(stage=stage,seconds=elapsed,kinematic=kinematic,collision_rejected=collision,
                    position_max_mm=metric.get('pos_err_mm',{}).get('max'),rotation_max_deg=metric.get('rot_err_deg',{}).get('max')))
                if success and elapsed<=a.budget:accepted.append((elapsed,selected.copy()))
                return success
            invalid=~eligible
            # Hard forbidden nodes; candidate shortages are recorded, not hidden.
            forbidden=invalid|(sc|ec if enabled else False)
            costs=torch.tensor(np.where(forbidden,np.inf,0.),device=DEVICE,dtype=q.dtype)
            with industrial_semantics('kinematics_debug',observe,lm_damping=.001):
                seed=physical_dp(robot,q,torch.zeros_like(costs),costs)
                observe(seed,'DP')
                if not accepted and pre_cost+time.perf_counter()-online_start<a.budget:
                    with tcp_frame(robot,problem,tool):
                        result=run_lm_optimization(problem,seed,max_n_steps=150,
                            tmax_sec=max(.001,a.budget-pre_cost-(time.perf_counter()-online_start)),
                            return_if_valid_after_n_steps=0,convergence_threshold=.005,verbosity=0)
                    observe(result.x_opt,'LM_return')
            if accepted:selected=accepted[0][1]
            elapsed=pre_cost+time.perf_counter()-online_start
            actual=robot.forward_kinematics_klampt(selected);final_sc,final_ec=scene.path(selected)
            metric=evaluate_path(selected,tcp_target,tool_poses(actual,tool),limits,self_collisions=final_sc,env_collisions=final_ec,scene='vehicle_env')
            # Both variants receive an independent final geometry audit. mesh_off
            # was allowed to stop kinematically; it never claims collision success.
            metric.update(task_id=path.parent.name,variant=name,success=bool(accepted) and metric['success'],
                accepted_kinematic_path=bool(accepted),first_valid_seconds=accepted[0][0] if accepted else None,
                measured_online_seconds=elapsed,pool_seconds=pool_seconds,candidate_collision_seconds=mask_seconds if enabled else 0.,
                geometry_scope=scene.scope,scope='industrial_nominal',industrial_success=False,
                q_sha256=hashlib.sha256(selected.tobytes()).hexdigest(),seed=a.seed)
            if not metric['success']:metric['status']='FAILED'
            np.savez_compressed(run/'path.npz',q=selected,target=target,actual=actual,
                **{key:data[key] for key in ['task_id','scope','T_C_B0','T_C_O','T_F_TCP','original_sample_indices'] if key in data})
            write_json(run/'metrics.json',metric);write_json(run/'trace.json',trace)
            row={key:metric[key] for key in ['task_id','variant','success','accepted_kinematic_path','first_valid_seconds','self_colliding_states','env_colliding_states','q_sha256']}
            pair.append(row);rows.append(row);print(row,flush=True)
        write_json(root/'completed.json',pair);write_json(out/'ledger.json',dict(planned_runs=len(paths)*2,completed_runs=len(rows),runs=rows))

if __name__=='__main__':main()
