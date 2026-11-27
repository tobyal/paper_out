"""ABB CppFlow adapter and same-constraint baselines, with independent anytime checks.

Verified industrial requests retain calibration gates. Nominal industrial
requests use provenance-bearing original RAPID targets and explicit assumptions.
"""
import argparse,csv,time,traceback
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256
from industrial_cppflow.robot import require_verified,jrl_robot,CalibrationMissing
from industrial_cppflow.evaluation import evaluate_path
from industrial_cppflow.learning import load_solver,refine_pose
from industrial_cppflow.upstream_adapter import industrial_semantics,physical_dp,make_sampler
from industrial_cppflow.nominal import external_series
from industrial_cppflow.geometry import tool_poses,angular_distance
from industrial_cppflow.tcp_optimization import tcp_frame


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--robot-config',required=True)
    p.add_argument('--checkpoint-root');p.add_argument('--target-npz',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--tool');p.add_argument('--wobj')
    p.add_argument('--assumption-debug',action='store_true');p.add_argument('--capsules')
    p.add_argument('--scope',choices=['synthetic_debug','industrial_nominal','verified_industrial'],default='verified_industrial')
    p.add_argument('--scene',choices=['kinematics_debug','self_only','vehicle_env'],default='self_only')
    p.add_argument('--method',choices=['CppFlow','A_flow','B_flow_DP','C_flow_LM','B0_fixed','B1_numeric','B2_numeric_DP','B3_numeric_DP_LM','B4_numeric_continuation'],default='CppFlow')
    p.add_argument('--seed',type=int,default=0);p.add_argument('--k',type=int,default=175)
    p.add_argument('--budget',type=float,default=60);p.add_argument('--resume',action='store_true')
    p.add_argument('--single-round',action='store_true',help='Same candidate budget for controlled module ablation')
    p.add_argument('--lm-damping',type=float,default=1e-6,help='Recorded sensitivity; official default is 1e-6')
    p.add_argument('--rail-mode',choices=['free_7dof','fixed_original'],default='free_7dof')
    p.add_argument('--tcp-residual',action='store_true',help='Optimize the same nominal TCP used for acceptance')
    p.add_argument('--stable-pose',action='store_true',help='Scaled SO(3) pose LM with bounded updates and backtracking')
    p.add_argument('--selection-policy',choices=['legacy','pose_first'],default='pose_first')
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    if (out/'metrics.json').exists():
        if a.resume:
            prior=read_json(out/'config.json')
            expected_scope='synthetic_debug' if a.assumption_debug else a.scope
            prior_scope=prior.get('scope','synthetic_debug' if prior.get('assumption_debug') else 'verified_industrial')
            if prior_scope!=expected_scope:raise ValueError('Resume experiment scope differs')
            for key in ('method','seed','k','budget','single_round','scene','assumption_debug','tcp_residual','stable_pose','selection_policy'):
                if prior.get(key)!=getattr(a,key):raise ValueError('Resume configuration mismatch: '+key)
            for key,default in (('lm_damping',1e-6),('rail_mode','free_7dof')):
                expected='fixed_original' if key=='rail_mode' and a.method=='B0_fixed' else getattr(a,key)
                if prior.get(key,default)!=expected:raise ValueError('Resume configuration mismatch: '+key)
            if prior['target_sha256']!=sha256(a.target_npz) or prior['urdf_sha256']!=sha256(a.urdf):
                raise ValueError('Resume input hashes differ')
            current_weights=sha256(Path(a.checkpoint_root)/'best_weights.pkl') if a.checkpoint_root else None
            if prior['weights_sha256']!=current_weights:raise ValueError('Resume model hash differs')
            return
        raise FileExistsError(out)
    # Snapshot implementation before execution. The workspace may be developed
    # while long experiments run; end-of-run hashes alone are not sufficient.
    implementation={}
    root=Path(__file__).resolve().parents[1]
    for source in [Path(__file__),*[root/'src/industrial_cppflow'/name for name in
            ('upstream_adapter.py','robot.py','geometry.py','evaluation.py','learning.py','nominal.py','tcp_optimization.py','numeric_continuation.py','stable_lm.py','quaternion_checks.py')]]:
        content=source.read_bytes();snapshot=out/'implementation'/source.name;snapshot.parent.mkdir(exist_ok=True)
        snapshot.write_bytes(content);implementation[source.name]=sha256(snapshot)
    cfg=read_json(a.robot_config)
    try:
        if a.assumption_debug:a.scope='synthetic_debug'
        if a.scope=='verified_industrial':require_verified(cfg,a.tool,a.wobj)
        if a.scene=='kinematics_debug' and a.scope=='verified_industrial':raise CalibrationMissing('kinematics_debug is never verified industrial')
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
    numerical=a.method.startswith(('B0_','B1_','B2_','B3_','B4_'))
    if not numerical and not a.checkpoint_root:raise ValueError('IKFlow methods require --checkpoint-root')
    # Supplying the checkpoint to numerical comparison runs preserves the
    # historical seeded RNG initialization. Pure numerical CLI use needs none.
    solver=None if numerical and not a.checkpoint_root else load_solver(a.urdf,a.checkpoint_root,robot)
    with np.load(a.target_npz) as archive:data={key:archive[key] for key in archive.files}
    if 'target' not in data:raise ValueError('Raw poses need explicit frame preparation: use prepare_nominal_tasks.py')
    target=np.asarray(data['target']);n=len(target)
    if a.scope=='industrial_nominal' and str(data.get('scope',''))!='industrial_nominal':
        raise ValueError('Nominal experiments require a provenance-bearing nominal target archive')
    if a.method=='B0_fixed' and 'external_axis_m' not in data:raise ValueError('Fixed mode needs observed external-axis series')
    if 'external_axis_m' in data:data['external_axis_m']=external_series(data['external_axis_m'],n)
    # Load the model in its original training domain first: its learned scaling
    # buffers must remain unchanged. Then constrain sampling/clamping/DP/LM and
    # independent validation to the same robot-specific experimental domain.
    if 'rail_limits_m' in data:
        rail=np.asarray(data['rail_limits_m'],float);original=np.asarray(robot.actuated_joints_limits)[0]
        if rail.shape!=(2,) or not original[0]<=rail[0]<rail[1]<=original[1]:raise ValueError('invalid rail search domain')
        robot._actuated_joint_limits=list(robot.actuated_joints_limits)
        robot._actuated_joint_limits[0]=tuple(rail)
    limits=np.array(robot.actuated_joints_limits);T=torch.tensor(target,dtype=torch.float32,device=DEVICE)
    tool=np.asarray(data.get('T_F_TCP',np.eye(4)));task_target=tool_poses(target,tool)
    def validate(q,actual,sc,position_mm=.1):
        value=evaluate_path(q,task_target,tool_poses(actual,tool),limits,self_collisions=sc,scene=a.scene,position_mm=position_mm)
        value['measured_frame']='flange_proxy' if np.allclose(tool,np.eye(4)) else 'nominal_tcp'
        value['flange_position_max_mm']=float(np.linalg.norm(actual[:,:3]-target[:,:3],axis=1).max()*1000)
        return value
    fixed_rail=None
    if a.method=='B0_fixed':a.rail_mode='fixed_original'
    if a.rail_mode=='fixed_original':
        if 'external_axis_m' not in data:raise ValueError('Fixed rail requires observed external-axis values')
        series=data['external_axis_m']
        if np.ptp(series)>1e-9:raise ValueError('This fixed-rail adapter requires a constant external axis within the process window')
        fixed_rail=float(series[0])
        if not limits[0,0]<=fixed_rail<=limits[0,1]:raise ValueError('Observed rail outside task domain')
        original_jacobian=robot.jacobian
        def fixed_jacobian(x,*args,**kwargs):
            jac=original_jacobian(x,*args,**kwargs);jac[:,:,0]=0;return jac
        robot.jacobian=fixed_jacobian
    problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,str(data.get('task_id','debug_path')),a.scope,[],[],[],[])
    sampler=None if solver is None else make_sampler(solver,a.k,a.budget)
    trace=[];valids=[];rounds=[];timing={'flow':0.,'numeric':0.,'dp':0.,'lm':0.,'collision':0.,'validation':0.}
    torch.cuda.synchronize();started=time.perf_counter();last=np.zeros((n,7))
    def observe(x,stage):
        nonlocal last
        torch.cuda.synchronize();v0=time.perf_counter();q=x.detach().cpu().numpy() if torch.is_tensor(x) else np.asarray(x)
        last=q.copy();actual=robot.forward_kinematics_klampt(q)
        sc=None
        if a.scene!='kinematics_debug':sc=np.array([robot.config_self_collides(row) for row in q])
        metrics=validate(q,actual,sc)
        if fixed_rail is not None:
            metrics['fixed_rail_max_error_m']=float(np.abs(q[:,0]-fixed_rail).max())
            metrics['conditions']['fixed_rail']=metrics['fixed_rail_max_error_m']<=1e-6
            if not metrics['conditions']['fixed_rail']:metrics['success']=False;metrics['status']='FAILED'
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
        fk=robot.forward_kinematics(q.reshape(-1,7)).reshape(len(q),n,7)
        if a.selection_policy=='pose_first':
            # Pose feasibility before continuity; include orientation and the
            # actual acceptance TCP. Sub-tolerance errors receive equal rank.
            actual=tool_poses(fk.detach().cpu().numpy().reshape(-1,7),tool).reshape(len(q),n,7)
            position=np.linalg.norm(actual[:,:,:3]-task_target[None,:,:3],axis=2)/.0001
            rotation=angular_distance(actual[:,:,3:],task_target[None,:,3:])/np.deg2rad(.1)
            pose_score=np.maximum(position,rotation)
            delta=np.abs(np.diff(q.detach().cpu().numpy(),axis=1));delta[:,:,0]/=.02;delta[:,:,1:]/=np.deg2rad(7)
            continuity=delta.max((1,2)) if n>1 else np.zeros(len(q))
            collision=(sc+ec).sum(1).cpu().numpy()
            order=np.lexsort((np.arange(len(q)),continuity,np.maximum(pose_score.max(1)-1,0),
                (pose_score>1).sum(1),collision))
            return q[int(order[0])]
        pos=torch.linalg.vector_norm(fk[:,:,:3]-T[:,:3],dim=2).mean(1)
        d=(q[:,1:]-q[:,:-1]).abs();d[:,:,0]/=.02;d[:,:,1:]/=np.deg2rad(7)
        penalty=(sc+ec).sum(1)*1000
        cost=penalty+d.amax((1,2))+pos
        return q[cost.argmin()]
    try:
        with industrial_semantics(a.scene,observe,a.lm_damping,fixed_rail,a.stable_pose):
            if a.method=='B4_numeric_continuation':
                from industrial_cppflow.numeric_continuation import solve
                with tcp_frame(robot,problem,tool,True):
                    chains,detail=measured('numeric',lambda:solve(robot,problem.target_path,a.k,
                        max(.001,a.budget-(time.perf_counter()-started))))
                write_json(out/'continuation.json',detail)
                # Validate completed chains independently, keeping all initial
                # seeds in the denominator and reporting a failed run if none pass.
                for chain in chains:
                    if observe(chain,'bounded_continuation'):break
                    if time.perf_counter()-started>a.budget:break
            elif a.method in ('B0_fixed','B1_numeric'):
                # Continuous numerical baseline: previous valid seed, then four
                # fixed RNG restarts. Same exact thresholds, no access to truth q.
                from scipy.optimize import least_squares
                from scipy.spatial.transform import Rotation
                from industrial_cppflow.geometry import pose_matrix
                rng=np.random.default_rng(a.seed);prev=(limits[:,0]+limits[:,1])/2;rows=[]
                for i,pose in enumerate(target):
                    fixed=fixed_rail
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
                        # A continuation seed already within the declared pose
                        # tolerances must not be discarded for a random branch
                        # merely because the latter has a smaller sub-tolerance
                        # residual. That caused large artificial joint jumps.
                        from industrial_cppflow.geometry import angular_distance
                        achieved=robot.forward_kinematics_klampt(candidate[1][None])[0]
                        pose_valid=np.linalg.norm(achieved[:3]-pose[:3])<=.0001 and np.rad2deg(angular_distance(achieved[3:],pose[3:]))<=.1
                        if pose_valid:
                            best=candidate;break
                        if time.perf_counter()-started>a.budget:break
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
                        if fixed_rail is not None:q[:,0]=fixed_rail
                        q=measured('numeric',lambda:refine_pose(robot,q,T.repeat(k,1),15)).reshape(k,n,7)
                    else:
                        latent=sampler._sample_latents(k,n)
                        q=measured('flow',lambda:torch.stack(sampler._get_k_ikflow_qpaths(T,latent,k)))
                        if fixed_rail is not None:q[:,:,0]=fixed_rail
                    sc,ec=measured('collision',lambda:masks(q))
                    candidates=q if candidates is None else torch.cat([candidates,q])
                    sc_all=sc if sc_all is None else torch.cat([sc_all,sc]);ec_all=ec if ec_all is None else torch.cat([ec_all,ec])
                    if a.method in ('A_flow','C_flow_LM'):path=select_without_dp(candidates,sc_all,ec_all)
                    else:path=measured('dp',lambda:physical_dp(robot,candidates,sc_all,ec_all))
                    observe(path,'seed');rounds.append({'round':round_id,'candidate_paths':len(candidates),'seconds':time.perf_counter()-started})
                    if a.method not in ('A_flow','B_flow_DP','B2_numeric_DP') and time.perf_counter()-started<a.budget:
                        with tcp_frame(robot,problem,tool,a.tcp_residual):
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
            metrics=validate(last,actual,sc)
            metrics['success']=False;metrics['status']='FAILED'
        actual=robot.forward_kinematics_klampt(last)
        # Re-query the selected path, never reuse KxN candidate masks or the last
        # rejected iterate when reporting sensitivity for the best valid path.
        sc=None if a.scene=='kinematics_debug' else np.array([robot.config_self_collides(row) for row in last])
        metrics.update(industrial_success=metrics['success'] and a.scope=='verified_industrial' and a.scene=='vehicle_env',
            formal_eligible=a.scope=='verified_industrial',method=a.method,seed=a.seed,scope=a.scope,
            nominal_kinematic_success=metrics['success'] and a.scope=='industrial_nominal',
            collision_validated=a.scene!='kinematics_debug' and metrics['success'],
            task_id=str(data.get('task_id','debug_path')),rail_limits_m=limits[0].tolist(),
            lm_damping=a.lm_damping,
            rail_mode=a.rail_mode,fixed_rail_value_m=fixed_rail,
            first_valid_seconds=min((v[1] for v in valids),default=None),
            success_2_5s=any(v[1]<=2.5 for v in valids),success_50s=any(v[1]<=50 for v in valids),
            failure_reason=None if valids else 'constraints_not_satisfied_within_budget')
        metrics['failed_conditions']=[key for key,value in metrics['conditions'].items() if not value]
        if fixed_rail is not None:metrics['fixed_rail_max_error_m']=float(np.abs(last[:,0]-fixed_rail).max())
        write_json(out/'metrics.json',metrics)
        sensitivity=validate(last,actual,sc,position_mm=1.)
        sensitivity['industrial_success']=False;write_json(out/'sensitivity_1mm.json',sensitivity)
        for name,values,columns in [('target_path',target,'x_m,y_m,z_m,qw,qx,qy,qz'),('joint_path',last,'external_axis_m,joint_1_rad,joint_2_rad,joint_3_rad,joint_4_rad,joint_5_rad,joint_6_rad'),('planned_flange_path',actual,'x_m,y_m,z_m,qw,qx,qy,qz')]:
            np.savetxt(out/(name+'.csv'),np.c_[np.arange(n),values],delimiter=',',header='sample_id,'+columns,comments='')
        extra={key:data[key] for key in ('task_id','scope','T_C_B0','T_C_O','T_F_TCP','source_poses','original_sample_indices') if key in data}
        np.savez_compressed(out/'path.npz',q=last,target=target,actual=actual,**extra)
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
            source_sha256=implementation['plan_cppflow.py'],target_sha256=sha256(a.target_npz),implementation_sha256=implementation,
            adapter_sha256=implementation['upstream_adapter.py'],
            DP='upstream recurrence/100 jointlimit +1000 collision penalties; physical deltas; 5 rad/m rail scaling',
            control='same 7DOF domain/target/thresholds for B1/B2/B3/CppFlow; B0 separate fixed domain'))

if __name__=='__main__':main()
