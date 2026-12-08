"""V4.2 cached-pool clearance reselection applied to the entire V5 population."""
import time
import numpy as np
import torch
from jrl.config import DEVICE
from cppflow.data_types import Problem,Constraints
from cppflow.optimization import run_lm_optimization
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.upstream_adapter import industrial_semantics,physical_dp
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.evaluation import evaluate_path
from v5_common import *

def repair(row,robot,scene,out,budget=50):
    identity=dict(task=row['task'],pool_sha256=row['pool_sha256'],target_sha256=row['target_sha256'],
        script_sha256=sha(__file__),clearance_scene_sha256=sha(ROOT/'src/industrial_cppflow/clearance_scene.py'),budget_s=budget,margin_mm=20)
    if (out/'metrics.json').exists():
        m=read(out/'metrics.json');assert m['identity']==identity and sha(out/'path.npz')==m['path_sha256'];return m
    out.mkdir(parents=True,exist_ok=True);data=load(ROOT/row['target']);pool=load(ROOT/row['pool']);Q=pool['q'];eligible=pool['pose_eligible'].copy();k,n,_=Q.shape
    robot._actuated_joint_limits=list(robot.actuated_joints_limits);robot._actuated_joint_limits[0]=tuple(data['rail_limits_m']);limits=np.array(robot.actuated_joints_limits)
    eligible &= np.isfinite(Q).all(2)&((Q>=limits[:,0])&(Q<=limits[:,1])).all(2)
    target=data['target'];tool=data['T_F_TCP'];tcp_target=tool_poses(target,tool);T=torch.tensor(target,device=DEVICE,dtype=torch.float32)
    problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,row['task'],'industrial_nominal',[],[],[],[])
    q=torch.tensor(Q,device=DEVICE);torch.cuda.synchronize();start=time.perf_counter();deadline=start+budget
    forbidden=np.ones(eligible.shape,bool);checked=0;incomplete=False
    for i,j in np.argwhere(eligible):
        if time.perf_counter()>deadline:incomplete=True;break
        sc,ec,_=scene.state(Q[i,j]);forbidden[i,j]=sc or ec;checked+=1
    mask_seconds=time.perf_counter()-start;np.savez_compressed(out/'mask.npz',forbidden=forbidden,eligible=eligible)
    trace=[];accepted=[];selected=load(ROOT/row['initial_path'])['q'].copy();latest=None
    def observe(x,stage):
        nonlocal selected,latest
        selected=x.detach().cpu().numpy().copy();actual=robot.forward_kinematics_klampt(selected)
        metric=evaluate_path(selected,tcp_target,tool_poses(actual,tool),limits,scene='kinematics_debug')
        latest=scene.verify_path(selected,deadline=deadline) if metric['success'] else None
        okay=metric['success'] and latest is not None and latest['passed'];elapsed=time.perf_counter()-start
        trace.append(dict(stage=stage,seconds=elapsed,kinematic=metric,interval=latest))
        if okay and elapsed<=budget:accepted.append((selected.copy(),elapsed,latest,stage))
        return okay
    missing=int(forbidden.all(0).sum())
    if not incomplete and not missing:
        costs=torch.tensor(np.where(forbidden,np.inf,0.),device=DEVICE,dtype=q.dtype)
        with industrial_semantics('kinematics_debug',observe,lm_damping=.001):
            seed=physical_dp(robot,q,torch.zeros_like(costs),costs);observe(seed,'DP')
            if not accepted and time.perf_counter()<deadline:
                with tcp_frame(robot,problem,tool):
                    result=run_lm_optimization(problem,seed,max_n_steps=150,tmax_sec=max(.001,deadline-time.perf_counter()),return_if_valid_after_n_steps=0,convergence_threshold=.005,verbosity=0)
                observe(result.x_opt,'LM_return')
    if accepted:selected=accepted[0][0];latest=accepted[0][2]
    elapsed=time.perf_counter()-start;actual=robot.forward_kinematics_klampt(selected)
    m=evaluate_path(selected,tcp_target,tool_poses(actual,tool),limits,scene='kinematics_debug')
    m.update(identity=identity,success=bool(accepted),interval=latest,incremental_seconds=elapsed,first_valid_seconds=accepted[0][1] if accepted else None,
        accepted_stage=accepted[0][3] if accepted else None,mask_seconds=mask_seconds,mask_nodes_checked=checked,mask_incomplete=incomplete,
        timesteps_without_pose_candidate=int((~eligible.any(0)).sum()),timesteps_without_clear_candidate=missing,
        reason='accepted' if accepted else ('mask_budget' if incomplete else 'candidate_shortage' if missing else 'optimization_or_interval'),
        timing_scope='Cached-pool masking/DP/TCP optimization/online interval checks; excludes initialization and independent audits')
    np.savez_compressed(out/'path.npz',q=selected,target=target,actual=actual,**{key:data[key] for key in ['task_id','scope','T_C_B0','T_C_O','T_F_TCP','original_sample_indices'] if key in data})
    m['path_sha256']=sha(out/'path.npz');write(out/'trace.json',trace);write(out/'metrics.json',m)
    print('RESELECT',row['task'],m['success'],m['reason'],elapsed,flush=True);return m

def main():
    selected={};robot=None;scene=None;base=None
    for row in sorted(population(),key=lambda r:(not r['reused'],not r.get('prior_final_accepted',False),r['task'])):
        row=wait_initial(row);task=row['task']
        while task not in read(OUT/'audit_initial/index.json'):time.sleep(3)
        audit_dir=ROOT/read(OUT/'audit_initial/index.json')[task]['directory'];a=read(audit_dir/'summary.json')
        if row.get('prior_final_accepted'):
            path=row['prior_final_path'];kind='reused_v42_reselection' if row['prior_replanned'] else 'direct'
            if row['prior_replanned']:audit_dir=ROOT/'results/v42/audit_repairs'/('flow_'+task)
            okay=True;seconds=0;stage=None
        elif row['initial_success'] and clear(a):
            path=row['initial_path'];kind='direct';okay=True;seconds=0;stage=None
        else:
            if robot is None:robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
            data=load(ROOT/row['target'])
            if base is None or not np.array_equal(base,data['T_C_B0']):
                base=data['T_C_B0'];scene=ClearanceScene(robot,base,.020);scene.state(np.mean(robot.actuated_joints_limits,axis=1));scene.distances(np.mean(robot.actuated_joints_limits,axis=1))
            folder=OUT/'reselection'/task;m=repair(row,robot,scene,folder)
            path=str((folder/'path.npz').relative_to(ROOT));okay=m['success'];seconds=m['incremental_seconds'];stage=m['accepted_stage'];kind='DP_reselection' if stage=='DP' else 'extra_optimization' if okay else 'failed_reselection';audit_dir=None
        selected[task]=dict(task=task,path=path,sha256=sha(ROOT/path),kind=kind,surface_online_passed=okay,initial_success=row['initial_success'],
            initial_seconds=row['initial_seconds'],reselection_new_seconds=seconds,accepted_stage=stage,
            existing_audit=str(audit_dir.relative_to(ROOT)) if audit_dir is not None else None)
        write(OUT/'selected.json',selected)
    write(OUT/'reselection_completed.json',dict(status='COMPLETED',tasks=len(selected)))

if __name__=='__main__':main()
