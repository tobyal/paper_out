"""Paired V3-protocol anytime runs on the fixed 180 mm industrial targets."""
import argparse
import time

import numpy as np
import torch
from cppflow.data_types import Constraints, Problem
from cppflow.optimization import run_lm_optimization
from jrl.config import DEVICE
from jrl.utils import set_seed

from industrial_cppflow.evaluation import evaluate_path
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.learning import load_solver
from industrial_cppflow.numeric_continuation import solve
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.upstream_adapter import industrial_semantics, make_sampler, physical_dp
from v5_common import read, sha, write
from v6_common import BUDGETS, DAMPING, K, OUT, SEED, URDF, WEIGHTS, Target, specification, task_population


def tensor(x):
    return torch.as_tensor(x,device=DEVICE,dtype=torch.float32)


def fence():
    if torch.cuda.is_available():
        torch.cuda.synchronize()


def independent(target,robot,limits,q):
    q=np.asarray(q,dtype=float)
    if not np.isfinite(q).all():
        return dict(success=False,finite=False)
    achieved=tool_poses(robot.forward_kinematics_klampt(q),target.tool)
    return evaluate_path(q,target.tcp,achieved,limits,scene="kinematics_debug")


def scalars(m):
    return dict(success=m["success"],position_mm=m.get("pos_err_mm",{}).get("max"),
                orientation_deg=m.get("rot_err_deg",{}).get("max"),
                joint_deg=m.get("mjac_revolute_deg"),rail_mm=m.get("mjac_prismatic_mm"),
                conditions=m.get("conditions",{}))


def problem(target,robot):
    return Problem(Constraints(.01,.1,7.,2.),tensor(target.flange),None,robot,target.task,
                   "industrial_nominal",[],[],[],[])


def trial(target,solver,method,folder):
    robot=solver.robot
    limits=target.configure(robot)
    task=problem(target,robot)
    budget=BUDGETS[-1]
    trace=[];rounds=[];first=None;last=None;saved=None;saved_metric=None
    set_seed(SEED)
    fence()
    start=time.perf_counter()

    def observe(x,stage):
        nonlocal first,last,saved,saved_metric
        q=x.detach().cpu().numpy() if torch.is_tensor(x) else x
        last=np.array(q,copy=True)
        m=independent(target,robot,limits,q)
        elapsed=time.perf_counter()-start
        trace.append(dict(stage=stage,seconds=elapsed,**scalars(m)))
        if m["success"] and elapsed<=budget and first is None:
            first=elapsed;saved=last.copy();saved_metric=scalars(m)
        return m["success"] and elapsed<=budget

    detail={}
    initial_pool=None
    initial_seed=None
    if method=="flow":
        sampler=make_sampler(solver,K,budget)
        pool=None
        with industrial_semantics("kinematics_debug",observe,lm_damping=DAMPING,stable_pose=True):
            while time.perf_counter()-start<budget and first is None:
                k=K if pool is None else 125
                t0=time.perf_counter()
                latent=sampler._sample_latents(k,target.n)
                chunk=torch.stack(sampler._get_k_ikflow_qpaths(task.target_path,latent,k))
                fence()
                flow_s=time.perf_counter()-t0
                pool=chunk if pool is None else torch.cat((pool,chunk))
                zeros=torch.zeros(pool.shape[:2],dtype=pool.dtype,device=pool.device)
                t0=time.perf_counter()
                seed=physical_dp(robot,pool,zeros,zeros)
                fence()
                dp_s=time.perf_counter()-t0
                if initial_pool is None:
                    initial_pool=chunk.detach().cpu().numpy()
                    initial_seed=seed.detach().cpu().numpy()
                rounds.append(dict(candidate_batch=k,cumulative=len(pool),sample_seconds=flow_s,dp_seconds=dp_s,
                                   seconds=time.perf_counter()-start))
                observe(seed,"DP")
                remaining=budget-(time.perf_counter()-start)
                if first is None and remaining>0:
                    with tcp_frame(robot,task,target.tool):
                        res=run_lm_optimization(task,seed,max_n_steps=75,tmax_sec=remaining,
                                               return_if_valid_after_n_steps=0,convergence_threshold=.005,verbosity=0)
                    observe(res.x_opt,"LM_return")
    else:
        with industrial_semantics("kinematics_debug",lm_damping=DAMPING),tcp_frame(robot,task,target.tool):
            chains,detail=solve(robot,task.target_path,K,budget)
        fence()
        detail["candidate_seconds"]=time.perf_counter()-start
        if detail["completed_waypoints"]==target.n:
            for q in chains:
                if observe(q,"bounded_continuation") or time.perf_counter()-start>budget:
                    break
        elif len(chains):
            last=chains[0].cpu().numpy()
    fence()
    elapsed=time.perf_counter()-start
    q=saved if saved is not None else last
    # Persist one path per method, plus the shared initial Flow evidence.
    if q is not None:
        path=folder/"path.npz"
        np.savez_compressed(path,**target.command(q,robot.forward_kinematics_klampt(q)))
        detail["path_sha256"]=sha(path)
    if initial_pool is not None:
        f=folder/"shared.npz"
        np.savez_compressed(f,raw=initial_pool,seed=initial_seed)
        detail["shared_sha256"]=sha(f)
    result=dict(task=target.task,method=method,first_valid_s=first,elapsed_s=elapsed,kinematic_success=first is not None,
                metrics=saved_metric if saved_metric is not None else (trace[-1] if trace else None),
                rounds=rounds,trace=trace,detail=detail,target_sha256=target.row["target_sha256"],nodes=target.n)
    write(folder/"result.json",result)
    return result


def main():
    a=argparse.ArgumentParser()
    a.add_argument("--only",nargs="+")
    a.add_argument("--shard",type=int,default=0)
    a.add_argument("--shards",type=int,default=1)
    args=a.parse_args()
    spec=specification()
    solver=load_solver(URDF,WEIGHTS)
    for j,r in enumerate(task_population()):
        t=r["task"]
        if j%args.shards!=args.shard or (args.only and t not in args.only):
            continue
        target=Target(r,spec["tools"])
        # Rotate the paired method order between successive tasks.
        order=("flow","numeric") if j%2==0 else ("numeric","flow")
        for method in order:
            folder=OUT/"e1"/t/method
            f=folder/"result.json"
            if f.exists():
                assert read(f)["target_sha256"]==r["target_sha256"]
                continue
            folder.mkdir(parents=True,exist_ok=True)
            result=trial(target,solver,method,folder)
            print(t,method,result["first_valid_s"],round(result["elapsed_s"],3),flush=True)
    if not args.only:
        write(OUT/f"e1_done_{args.shard}.json",dict(shard=args.shard,shards=args.shards,methods=2))

if __name__=="__main__":
    main()
