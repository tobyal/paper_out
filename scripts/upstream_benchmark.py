"""Run untouched upstream planner, save paths and independently recalculate metrics."""
import argparse
import csv
import dataclasses
import json
import os
from pathlib import Path
import subprocess
import time
import traceback
import numpy as np

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--problem',required=True);p.add_argument('--seed',type=int,default=0)
    p.add_argument('--budget',type=float,default=60);p.add_argument('--output-root',required=True)
    p.add_argument('--resume',action='store_true')
    args=p.parse_args();out=Path(args.output_root)
    if (out/'metrics.json').exists():
        if args.resume:return
        raise FileExistsError(out)
    out.mkdir(parents=True,exist_ok=True)
    from industrial_cppflow.io import write_json,sha256
    write_json(out/'config.json',vars(args))
    try:
        import torch
        from cppflow.planners import CppFlowPlanner
        from cppflow.data_types import Constraints,PlannerSettings
        from cppflow.data_type_utils import problem_from_filename
        from cppflow.utils import set_seed
        from cppflow.collision_detection import qpaths_batched_self_collisions,qpaths_batched_env_collisions
        from industrial_cppflow.evaluation import evaluate_path
        from industrial_cppflow.preprocessing import write_poses
        set_seed(args.seed)
        problem=problem_from_filename(Constraints(.01,.1,7.,2.),args.problem)
        settings=PlannerSettings(k=175,tmax_sec=args.budget,anytime_mode_enabled=False,
                                 do_rerun_if_large_dp_search_mjac=True,do_rerun_if_optimization_fails=True,verbosity=1)
        t=time.perf_counter();planner=CppFlowPlanner(settings,problem.robot)
        torch.cuda.synchronize();load_seconds=time.perf_counter()-t
        t=time.perf_counter();result=planner.generate_plan(problem);torch.cuda.synchronize();elapsed=time.perf_counter()-t
        q=result.plan.q_path.detach().cpu().numpy()
        reference=problem.target_path.detach().cpu().numpy()
        actual=problem.robot.forward_kinematics_klampt(q)
        # Recompute capsule tests, rather than trust the Plan masks.
        with torch.inference_mode():
            sc=qpaths_batched_self_collisions(problem,result.plan.q_path[None]).flatten().cpu().numpy()
            ec=qpaths_batched_env_collisions(problem,result.plan.q_path[None]).flatten().cpu().numpy()
        joints=problem.robot._end_effector_kinematic_chain
        types=[j.joint_type for j in joints if j.is_actuated]
        prism=[i for i,x in enumerate(types) if x=='prismatic']
        continuous=[i for i,x in enumerate(types) if x=='continuous']
        metrics=evaluate_path(q,reference,actual,problem.robot.actuated_joints_limits,prism,
                              sc,ec,'vehicle_env',continuous_indices=continuous)
        metrics.update(experiment='E0',problem=args.problem,method='official_CppFlow',seed=args.seed,
                       upstream_is_valid=bool(result.plan.is_valid),industrial_success=False,
                       validation_scope='Klampt FK and fresh JRL capsule queries; no Isaac/dense validation',
                       joint_types=types,planning_seconds=elapsed,model_load_seconds=load_seconds,
                       first_valid_seconds=elapsed if metrics['success'] else None,
                       first_valid_time_definition='conservative returned-plan wall clock including validation below')
        valid_time=time.perf_counter()-t
        metrics['first_valid_seconds']=valid_time if metrics['success'] else None
        metrics['success_at_2_5s']=metrics['success'] and valid_time<=2.5
        metrics['success_at_50s']=metrics['success'] and valid_time<=50
        metrics['success_within_budget']=metrics['success'] and valid_time<=args.budget
        write_json(out/'metrics.json',metrics)
        sensitivity=evaluate_path(q,reference,actual,problem.robot.actuated_joints_limits,prism,sc,ec,'vehicle_env',position_mm=1.,continuous_indices=continuous)
        write_json(out/'sensitivity_1mm.json',sensitivity)
        write_json(out/'timing.json',dict(upstream=dataclasses.asdict(result.timing),wall_planning=elapsed,load=load_seconds,validation=valid_time-elapsed))
        write_json(out/'collision_report.json',{'self_colliding_states':sc.tolist(),'env_colliding_states':ec.tolist(),'basis':'upstream capsule model, fresh evaluation'})
        write_poses(out/'target_path.csv',reference);write_poses(out/'planned_tcp_path.csv',actual)
        with (out/'joint_path.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['sample_id',*problem.robot.actuated_joint_names]);w.writerows([[i,*row] for i,row in enumerate(q)])
        np.savez_compressed(out/'paths.npz',q=q,target=reference,actual=actual)
        write_json(out/'provenance.json',{'urdf_sha256':sha256(problem.robot._urdf_filepath),
                   'cppflow_commit':subprocess.check_output(['git','-C','external/cppflow','rev-parse','HEAD'],text=True).strip(),
                   'model_name':planner.ikflow_model_name,'torch_version':torch.__version__,'cuda_version':torch.version.cuda,
                   'gpu':torch.cuda.get_device_name(),'device_mask':os.environ.get('CUDA_VISIBLE_DEVICES')})
        print(json.dumps({k:v for k,v in metrics.items() if not k.startswith('per_sample')},indent=2),flush=True)
    except Exception:
        error=traceback.format_exc();(out/'error.txt').write_text(error)
        write_json(out/'metrics.json',{'status':'FAILED','success':False,'experiment':'E0','problem':args.problem,'method':'official_CppFlow','seed':args.seed,'failure_reason':'dependency_or_runtime_failure','error':error})
        raise

if __name__=='__main__':main()
