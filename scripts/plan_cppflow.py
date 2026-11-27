"""ABB CppFlow adapter and same-constraint baselines, with independent anytime checks.

Formal industrial requests stop at the explicit calibration gate. Synthetic
FK paths exercise the implementation without pretending to solve RAPID tasks.
"""
import argparse,csv,time,traceback
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256
from industrial_cppflow.robot import require_verified,jrl_robot,CalibrationMissing
from industrial_cppflow.evaluation import evaluate_path
from industrial_cppflow.learning import load_solver,refine_pose
from industrial_cppflow.upstream_adapter import industrial_semantics,physical_dp,make_sampler


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--robot-config',required=True)
    p.add_argument('--checkpoint-root');p.add_argument('--target-npz',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--tool');p.add_argument('--wobj')
    p.add_argument('--assumption-debug',action='store_true');p.add_argument('--capsules')
    p.add_argument('--scene',choices=['kinematics_debug','self_only','vehicle_env'],default='self_only')
    p.add_argument('--method',choices=['CppFlow','A_flow','B_flow_DP','C_flow_LM','B0_fixed','B1_numeric','B2_numeric_DP','B3_numeric_DP_LM'],default='CppFlow')
    p.add_argument('--seed',type=int,default=0);p.add_argument('--k',type=int,default=175)
    p.add_argument('--budget',type=float,default=60);p.add_argument('--resume',action='store_true')
    p.add_argument('--single-round',action='store_true',help='Same candidate budget for controlled module ablation')
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    if (out/'metrics.json').exists():
        if a.resume:return
        raise FileExistsError(out)
    cfg=read_json(a.robot_config)
    try:
        if not a.assumption_debug:require_verified(cfg,a.tool,a.wobj)
        if a.scene=='kinematics_debug' and not a.assumption_debug:raise CalibrationMissing('kinematics_debug is never formal')
        if a.scene=='vehicle_env':raise CalibrationMissing('vehicle_env planning proxies and tool installation unverified')
    except CalibrationMissing as e:
        write_json(out/'metrics.json',{'status':'BLOCKED','success':False,'failure_reason':'calibration_missing','details':str(e)});return
    import torch
    from jrl.config import DEVICE
    from jrl.utils import set_seed
    from cppflow.data_types import Problem,Constraints
    from cppflow.optimization import run_lm_optimization
    set_seed(a.seed);caps=None
    if a.scene!='kinematics_debug':
        if not a.capsules:raise CalibrationMissing('self_only requires explicit collision proxy')
        caps={k:None if v is None else torch.tensor(v,device=DEVICE) for k,v in read_json(a.capsules)['capsules'].items()}
    robot=jrl_robot(a.urdf,caps)
    numerical=a.method.startswith(('B0_','B1_','B2_','B3_'))
    if not numerical and not a.checkpoint_root:raise ValueError('IKFlow methods require --checkpoint-root')
    # Supplying the checkpoint to numerical comparison runs preserves the
    # historical seeded RNG initialization. Pure numerical CLI use needs none.
    solver=None if numerical and not a.checkpoint_root else load_solver(a.urdf,a.checkpoint_root,robot)
    data=np.load(a.target_npz);target=np.asarray(data['target']);n=len(target)
    if a.method=='B0_fixed' and 'external_axis_m' not in data:raise ValueError('Fixed mode needs observed external-axis series')
    limits=np.array(robot.actuated_joints_limits);T=torch.tensor(target,dtype=torch.float32,device=DEVICE)
    problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,'debug_path','ABB_debug',[],[],[],[])
    sampler=None if solver is None else make_sampler(solver,a.k,a.budget)
    trace=[];valids=[];rounds=[];timing={'flow':0.,'numeric':0.,'dp':0.,'lm':0.,'collision':0.,'validation':0.}
    torch.cuda.synchronize();started=time.perf_counter();last=np.zeros((n,7))
    def observe(x,stage):
        nonlocal last
        torch.cuda.synchronize();v0=time.perf_counter();q=x.detach().cpu().numpy() if torch.is_tensor(x) else np.asarray(x)
        last=q.copy();actual=robot.forward_kinematics_klampt(q)
        sc=None
        if a.scene!='kinematics_debug':sc=np.array([robot.config_self_collides(row) for row in q])
        metrics=evaluate_path(q,target,actual,limits,self_collisions=sc,scene=a.scene)
        elapsed=time.perf_counter()-started;timing['validation']+=time.perf_counter()-v0
        trace.append({'stage':stage,'seconds':elapsed,'success':metrics['success'],
                      'position_max_mm':metrics['pos_err_mm']['max'],'rotation_max_deg':metrics['rot_err_deg']['max'],
                      'mjac_revolute_deg':metrics['mjac_revolute_deg'],'mjac_prismatic_mm':metrics['mjac_prismatic_mm']})
        if metrics['success'] and elapsed<=a.budget:
            # Predeclared physical normalized bottleneck objective; separate travel is reported.
            score=max(metrics['mjac_revolute_deg']/7,metrics['mjac_prismatic_mm']/20)
            valids.append((score,elapsed,q.copy(),metrics))
        return metrics['success']
    def measured(name,fn):
        torch.cuda.synchronize();t0=time.perf_counter();value=fn();torch.cuda.synchronize()
        timing[name]+=time.perf_counter()-t0;return value
    def masks(q):
        if a.scene=='kinematics_debug':return torch.zeros(q.shape[:2],device=DEVICE),torch.zeros(q.shape[:2],device=DEVICE)
        from cppflow.collision_detection import qpaths_batched_self_collisions,qpaths_batched_env_collisions
        return qpaths_batched_self_collisions(problem,q),qpaths_batched_env_collisions(problem,q)
    def select_without_dp(q,sc,ec):
        # Identical deterministic seed rule for A and C: penalties then physical
        # normalized bottleneck then pose error, stable lowest-index tie break.
        fk=robot.forward_kinematics(q.reshape(-1,7)).reshape(len(q),n,7)
        pos=torch.linalg.vector_norm(fk[:,:,:3]-T[:,:3],dim=2).mean(1)
        d=(q[:,1:]-q[:,:-1]).abs();d[:,:,0]/=.02;d[:,:,1:]/=np.deg2rad(7)
        penalty=(sc+ec).sum(1)*1000
        cost=penalty+d.amax((1,2))+pos
        return q[cost.argmin()]
    try:
        with industrial_semantics(a.scene,observe):
            if a.method in ('B0_fixed','B1_numeric'):
                # Continuous numerical baseline: previous valid seed, then four
                # fixed RNG restarts. Same exact thresholds, no access to truth q.
                from scipy.optimize import least_squares
                from scipy.spatial.transform import Rotation
                from industrial_cppflow.geometry import pose_matrix
                rng=np.random.default_rng(a.seed);prev=(limits[:,0]+limits[:,1])/2;rows=[]
                for i,pose in enumerate(target):
                    fixed=float(data['external_axis_m'][i]) if a.method=='B0_fixed' else None
                    indices=np.arange(1,7) if fixed is not None else np.arange(7)
                    def expand(x):
                        q=prev.copy();q[indices]=x
                        if fixed is not None:q[0]=fixed
                        return q
                    target_R=pose_matrix(pose)[:3,:3]
                    def residual(x):
                        actual=robot.forward_kinematics_klampt(expand(x)[None])[0]
                        R=pose_matrix(actual)[:3,:3]
                        return np.r_[(actual[:3]-pose[:3])*3.5,Rotation.from_matrix(target_R@R.T).as_rotvec()*.35]
                    best=None
                    for attempt in range(5):
                        seed=prev if attempt==0 else rng.uniform(limits[:,0]+1e-6,limits[:,1]-1e-6)
                        result=least_squares(residual,seed[indices],bounds=(limits[indices,0]+1e-6,limits[indices,1]-1e-6),max_nfev=150)
                        candidate=(float(np.linalg.norm(result.fun)),expand(result.x))
                        if best is None or candidate[0]<best[0]:best=candidate
                        if candidate[0]<1e-5 or time.perf_counter()-started>a.budget:break
                    prev=best[1];rows.append(prev.copy())
                    if time.perf_counter()-started>a.budget:break
                timing['numeric']=time.perf_counter()-started
                if len(rows)==n:observe(np.array(rows),'continuous_numerical')
                else:last=np.r_[rows,np.repeat(prev[None],n-len(rows),axis=0)];observe(last,'timeout_incomplete')
            else:
                candidates=None;sc_all=None;ec_all=None;round_id=0
                while time.perf_counter()-started<a.budget:
                    k=a.k if round_id==0 else 125
                    if a.method.startswith(('B2_','B3_')):
                        lim=torch.as_tensor(limits,device=DEVICE,dtype=T.dtype)
                        q=lim[:,0]+torch.rand((k*n,7),device=DEVICE)*(lim[:,1]-lim[:,0])
                        q=measured('numeric',lambda:refine_pose(robot,q,T.repeat(k,1),15)).reshape(k,n,7)
                    else:
                        latent=sampler._sample_latents(k,n)
                        q=measured('flow',lambda:torch.stack(sampler._get_k_ikflow_qpaths(T,latent,k)))
                    sc,ec=measured('collision',lambda:masks(q))
                    candidates=q if candidates is None else torch.cat([candidates,q])
                    sc_all=sc if sc_all is None else torch.cat([sc_all,sc]);ec_all=ec if ec_all is None else torch.cat([ec_all,ec])
                    if a.method in ('A_flow','C_flow_LM'):path=select_without_dp(candidates,sc_all,ec_all)
                    else:path=measured('dp',lambda:physical_dp(robot,candidates,sc_all,ec_all))
                    observe(path,'seed');rounds.append({'round':round_id,'candidate_paths':len(candidates),'seconds':time.perf_counter()-started})
                    if a.method not in ('A_flow','B_flow_DP','B2_numeric_DP') and time.perf_counter()-started<a.budget:
                        res=measured('lm',lambda:run_lm_optimization(problem,path,max_n_steps=75,
                            tmax_sec=max(.001,a.budget-(time.perf_counter()-started)),return_if_valid_after_n_steps=0,
                            convergence_threshold=.005,verbosity=0))
                        observe(res.x_opt,'LM_return')
                    if valids or a.single_round or a.method!='CppFlow':break
                    round_id+=1
        if valids:_,_,last,metrics=min(valids,key=lambda v:(v[0],v[1]))
        else:
            actual=robot.forward_kinematics_klampt(last)
            sc=None if a.scene=='kinematics_debug' else np.array([robot.config_self_collides(row) for row in last])
            metrics=evaluate_path(last,target,actual,limits,self_collisions=sc,scene=a.scene)
            metrics['success']=False;metrics['status']='FAILED'
        actual=robot.forward_kinematics_klampt(last)
        metrics.update(industrial_success=False if a.assumption_debug else metrics['industrial_success'],
            formal_eligible=not a.assumption_debug,method=a.method,seed=a.seed,scope='ASSUMPTION diagnostic' if a.assumption_debug else 'industrial',
            first_valid_seconds=min((v[1] for v in valids),default=None),
            success_2_5s=any(v[1]<=2.5 for v in valids),success_50s=any(v[1]<=50 for v in valids),
            failure_reason=None if valids else 'constraints_not_satisfied_within_budget')
        write_json(out/'metrics.json',metrics)
        sensitivity=evaluate_path(last,target,actual,limits,scene=a.scene,position_mm=1.,self_collisions=sc if a.scene!='kinematics_debug' else None)
        sensitivity['industrial_success']=False;write_json(out/'sensitivity_1mm.json',sensitivity)
        for name,values,columns in [('target_path',target,'x_m,y_m,z_m,qw,qx,qy,qz'),('joint_path',last,'external_axis_m,joint_1_rad,joint_2_rad,joint_3_rad,joint_4_rad,joint_5_rad,joint_6_rad'),('planned_flange_path',actual,'x_m,y_m,z_m,qw,qx,qy,qz')]:
            np.savetxt(out/(name+'.csv'),np.c_[np.arange(n),values],delimiter=',',header='sample_id,'+columns,comments='')
        np.savez_compressed(out/'path.npz',q=last,target=target,actual=actual)
        write_json(out/'collision_report.json',{'scope':a.scene,'status':'DISABLED_EXPLICIT_DEBUG' if a.scene=='kinematics_debug' else 'KLAMPT_MESH_QUERY',
            'proxy':'PCA enclosing capsules' if caps else None,'tool_geometry':'BLOCKED','physical_rail':'BLOCKED','industrial_success':False})
    except Exception:
        error=traceback.format_exc();(out/'error.txt').write_text(error)
        write_json(out/'metrics.json',{'status':'FAILED','success':False,'error':error,'failure_reason':'dependency_or_resource_blocked','industrial_success':False});raise
    finally:
        timing['total']=time.perf_counter()-started
        write_json(out/'timing.json',dict(timing,scope='planning after model loading; validation INCLUDED; LM includes its validation subcalls'))
        write_json(out/'optimizer_trace.json',trace);write_json(out/'rounds.json',rounds)
        write_json(out/'config.json',dict(vars(a),urdf_sha256=sha256(a.urdf),weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl') if solver else None,
            source_sha256=sha256(__file__),target_sha256=sha256(a.target_npz),
            adapter_sha256=sha256(Path(__file__).resolve().parents[1]/'src/industrial_cppflow/upstream_adapter.py'),
            DP='upstream recurrence/100 jointlimit +1000 collision penalties; physical deltas; 5 rad/m rail scaling',
            control='same 7DOF domain/target/thresholds for B1/B2/B3/CppFlow; B0 separate fixed domain'))

if __name__=='__main__':main()
