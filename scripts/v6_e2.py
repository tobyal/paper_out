"""Shared-seed, optimization-only TCP LM ablation and shared geometry pools."""
import argparse
from contextlib import ExitStack
import time
from types import SimpleNamespace

import numpy as np
from cppflow.optimization import run_lm_optimization

from industrial_cppflow.learning import load_solver, refine_pose
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.upstream_adapter import industrial_semantics
from v5_common import load, read, sha, write
from v6_common import BUDGETS, DAMPING, MESH_K, OUT, URDF, WEIGHTS, Target, specification, task_population
from v6_e1 import fence, independent, problem, scalars, tensor

METHODS=("flange", "tcp", "bounded_tcp")
POSE_STEPS=40


def refine(robot,target,raw,method):
    """Existing batched pose update, with no DP, projection or branch rescue."""
    p=problem(target,robot)
    x=tensor(raw)
    batches=[]
    with industrial_semantics("kinematics_debug",lm_damping=DAMPING,stable_pose=method=="bounded_tcp"):
        for batch in x.split(max(1, min(64, 12000//target.n))):
            bp=SimpleNamespace(target_path=p.target_path.repeat(len(batch),1))
            with tcp_frame(robot,bp,target.tool,enabled=method!="flange"):
                q=refine_pose(robot,batch.reshape(-1,7).clone(),bp.target_path,POSE_STEPS)
            batches.append(q.reshape(len(batch),target.n,7).cpu().numpy())
    return np.concatenate(batches)


def score(m):
    values=[m["position_mm"],m["orientation_deg"],m["joint_deg"],m["rail_mm"]]
    return max(x/y if x is not None else float("inf") for x,y in zip(values,(.1,.1,7,20)))


def path_trial(robot,target,limits,seed,method,folder):
    p=problem(target,robot)
    x=tensor(seed).clone()
    first=None
    best=seed.copy()
    trace=[]
    fence()
    start=time.perf_counter()

    def observer(q,stage):
        nonlocal first,best
        a=q.detach().cpu().numpy()
        m=scalars(independent(target,robot,limits,a))
        ts=time.perf_counter()-start
        record=dict(stage=stage,seconds=ts,**m)
        if not trace or score(record)<score(min(trace,key=score)):
            best=a.copy()
        trace.append(record)
        if m["success"] and ts<=BUDGETS[-1] and first is None:
            first=record
        return m["success"] and ts<=BUDGETS[-1]

    observer(x,"initial_DP")
    if first is None:
        with ExitStack() as ctx:
            ctx.enter_context(industrial_semantics("kinematics_debug",observer,lm_damping=DAMPING,
                                                  stable_pose=method=="bounded_tcp"))
            ctx.enter_context(tcp_frame(robot,p,target.tool,enabled=method!="flange"))
            opt=run_lm_optimization(p,x,max_n_steps=75,tmax_sec=BUDGETS[-1]-(time.perf_counter()-start),
                                    return_if_valid_after_n_steps=0,convergence_threshold=.005,verbosity=0)
        observer(opt.x_opt,"LM_return")
    fence()
    elapsed=time.perf_counter()-start
    # Save an accepted state preferentially, else the best diagnostic state.
    f=folder/"path.npz"
    np.savez_compressed(f,**target.command(best,robot.forward_kinematics_klampt(best)))
    by_budget={}
    for t in BUDGETS:
        eligible=[r for r in trace if r["seconds"]<=t]
        by_budget[str(t)]=min(eligible,key=lambda m:(not m["success"],score(m))) if eligible else None
    return dict(path_sha256=sha(f),elapsed_s=elapsed,first_valid_s=None if first is None else first["seconds"],
                by_budget=by_budget,terminal=trace[-1],trace=trace,projection=False)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--once",action="store_true")
    p.add_argument("--only",nargs="+")
    p.add_argument("--shard",type=int,default=0)
    p.add_argument("--shards",type=int,default=1)
    args=p.parse_args()
    spec=specification()
    robot=load_solver(URDF,WEIGHTS).robot
    tasks=[(i,row) for i,row in enumerate(task_population()) if i%args.shards==args.shard
           and (not args.only or row["task"] in args.only)]
    while tasks:
        pending=[]
        for i,row in tasks:
            t=row["task"]
            folder=OUT/"e2"/t
            source=OUT/"e1"/t/"flow"
            marker=source/"result.json"
            if not marker.exists():
                pending.append((i,row))
                continue
            if (folder/"result.json").exists():
                continue
            f=source/"shared.npz"
            digest=sha(f)
            assert read(marker)["detail"]["shared_sha256"]==digest
            shared=load(f)
            target=Target(row,spec["tools"])
            limits=target.configure(robot)
            raw=shared["raw"][:MESH_K]
            eligible=target.pose_eligible(raw,robot,limits)
            order=METHODS[i%3:]+METHODS[:i%3]
            results={}
            for method in order:
                sub=folder/method
                sub.mkdir(parents=True,exist_ok=True)
                summary=sub/"result.json"
                if summary.exists():
                    info=read(summary)
                    assert info["shared_sha256"]==digest and sha(sub/"pool.npz")==info["pool_sha256"]
                else:
                    info=path_trial(robot,target,limits,shared["seed"],method,sub)
                    fence()
                    then=time.perf_counter()
                    q=refine(robot,target,raw,method)
                    mask=target.pose_eligible(q,robot,limits)
                    pool_time=time.perf_counter()-then
                    pool=sub/"pool.npz"
                    np.savez_compressed(pool,q=q,eligible=mask,raw_eligible=eligible)
                    info.update(shared_sha256=digest,pool_sha256=sha(pool),pool_seconds=pool_time,
                                eligible_nodes=int(mask.sum()),eligible_layers=int(mask.any(0).sum()),
                                converted=int((mask&~eligible).sum()),lost=int((eligible&~mask).sum()),
                                total_candidate_nodes=mask.size,pose_steps=POSE_STEPS)
                    write(summary,info)
                results[method]=dict(first_valid_s=info["first_valid_s"],eligible_nodes=info["eligible_nodes"])
            write(folder/"result.json",dict(task=t,target_sha256=row["target_sha256"],shared_sha256=digest,
                                           methods=results,initial_pose_nodes=int(eligible.sum()),nodes=target.n))
            print(t,results,flush=True)
        tasks=pending
        if args.once:
            break
        if tasks:
            time.sleep(3)
    if not args.only and not tasks:
        write(OUT/f"e2_done_{args.shard}.json",dict(shard=args.shard,shards=args.shards))
        if len(list((OUT/"e2").glob("*/result.json")))==162:
            write(OUT/"e2_done.json",dict(tasks=162,methods=3))

if __name__=="__main__":
    main()
