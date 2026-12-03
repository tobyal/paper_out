"""Necessary V4.2 replanning from unchanged saved Flow/numerical candidate pools.

No network training/inference is repeated. Pool generation time is historical;
new masking, official DP/LM and interval checks have their own measured budget.
"""
import argparse,time,json
from pathlib import Path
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
from v42_common import *

def main():
    p=argparse.ArgumentParser();p.add_argument('--keys',nargs='+',required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--margin-mm',type=float,default=20);p.add_argument('--budget',type=float,default=50);a=p.parse_args()
    rows=[r for r in cohort() if r['key'] in a.keys];assert len(rows)==len(a.keys)
    a.output.mkdir(parents=True,exist_ok=True);robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');scene=None;base=None
    for row in rows:
        out=a.output/row['key'];out.mkdir(parents=True,exist_ok=True);target_path=ROOT/'results/industrial_nominal/targets/tool_offset_0.59'/row['task']/'target.npz'
        identity=dict(source_path_sha256=row['sha256'],candidate_pool_sha256=sha(ROOT/row['pool']),target_sha256=sha(target_path),
            script_sha256=sha(__file__),scene_sha256=sha(ROOT/'src/industrial_cppflow/clearance_scene.py'),margin_mm=a.margin_mm,budget_s=a.budget)
        if (out/'metrics.json').exists():
            assert json.loads((out/'metrics.json').read_text())['identity']==identity;continue
        data=load(target_path);pool=load(ROOT/row['pool']);Q=pool['q'];eligible=pool['pose_eligible'].copy();k,n,_=Q.shape
        if base is None or not np.array_equal(base,data['T_C_B0']):
            base=data['T_C_B0'];scene=ClearanceScene(robot,base,a.margin_mm/1000)
            scene.state(np.mean(robot.actuated_joints_limits,axis=1));scene.distances(np.mean(robot.actuated_joints_limits,axis=1))
        robot._actuated_joint_limits=list(robot.actuated_joints_limits);robot._actuated_joint_limits[0]=tuple(data['rail_limits_m']);limits=np.array(robot.actuated_joints_limits)
        eligible &= np.isfinite(Q).all(2)&((Q>=limits[:,0])&(Q<=limits[:,1])).all(2)
        target=data['target'];tool=data['T_F_TCP'];tcp_target=tool_poses(target,tool);T=torch.tensor(target,device=DEVICE,dtype=torch.float32)
        problem=Problem(Constraints(.01,.1,7.,2.),T,None,robot,row['task'],'industrial_nominal',[],[],[],[])
        q=torch.tensor(Q,device=DEVICE);torch.cuda.synchronize();start=time.perf_counter();deadline=start+a.budget
        forbidden=np.ones(eligible.shape,bool);checked=0;mask_incomplete=False
        for i,j in np.argwhere(eligible):
            if time.perf_counter()>deadline:mask_incomplete=True;break
            sc,ec,_=scene.state(Q[i,j]);forbidden[i,j]=sc or ec;checked+=1
        mask_seconds=time.perf_counter()-start;np.savez_compressed(out/'clearance_mask.npz',forbidden=forbidden,eligible=eligible)
        trace=[];accepted=[];selected=load(ROOT/row['path'])['q'].copy();latest_interval=None
        def observe(x,stage):
            nonlocal selected,latest_interval
            selected=x.detach().cpu().numpy().copy();actual=robot.forward_kinematics_klampt(selected)
            metric=evaluate_path(selected,tcp_target,tool_poses(actual,tool),limits,scene='kinematics_debug')
            interval=scene.verify_path(selected,deadline=deadline) if metric['success'] else None;latest_interval=interval
            okay=metric['success'] and interval is not None and interval['passed'];elapsed=time.perf_counter()-start
            trace.append(dict(stage=stage,seconds=elapsed,kinematic_success=metric['success'],interval=interval))
            if okay and elapsed<=a.budget:accepted.append((selected.copy(),elapsed,interval))
            return okay
        missing=int((forbidden.all(0)).sum())
        if not mask_incomplete and not missing:
            costs=torch.tensor(np.where(forbidden,np.inf,0.),device=DEVICE,dtype=q.dtype)
            with industrial_semantics('kinematics_debug',observe,lm_damping=.001):
                seed=physical_dp(robot,q,torch.zeros_like(costs),costs);observe(seed,'DP')
                if not accepted and time.perf_counter()<deadline:
                    with tcp_frame(robot,problem,tool):
                        result=run_lm_optimization(problem,seed,max_n_steps=150,tmax_sec=max(.001,deadline-time.perf_counter()),
                            return_if_valid_after_n_steps=0,convergence_threshold=.005,verbosity=0)
                    observe(result.x_opt,'LM_return')
        if accepted:selected=accepted[0][0];latest_interval=accepted[0][2]
        elapsed=time.perf_counter()-start;actual=robot.forward_kinematics_klampt(selected)
        metric=evaluate_path(selected,tcp_target,tool_poses(actual,tool),limits,scene='kinematics_debug')
        metric.update(identity=identity,task_id=row['task'],method=row['method'],success=bool(accepted),
            interval=latest_interval,first_valid_incremental_seconds=accepted[0][1] if accepted else None,measured_incremental_seconds=elapsed,
            mask_seconds=mask_seconds,mask_nodes_checked=checked,mask_incomplete=mask_incomplete,timesteps_without_clear_candidate=missing,
            reused_candidate_pool=True,previous_run_seconds=row['old_seconds'],timing_scope='Incremental cached-pool repair; excludes historical generation and independent FCL/containment audit',
            containment_status='PENDING_INDEPENDENT_AUDIT',industrial_success=False)
        metric['status']='PASSED_SURFACE_INTERVAL' if accepted else 'FAILED'
        np.savez_compressed(out/'path.npz',q=selected,target=target,actual=actual,
            **{key:data[key] for key in ['task_id','scope','T_C_B0','T_C_O','T_F_TCP','original_sample_indices'] if key in data})
        write(out/'trace.json',trace);write(out/'metrics.json',metric);print('REPLAN',row['key'],metric['success'],elapsed,missing,flush=True)

if __name__=='__main__':main()
