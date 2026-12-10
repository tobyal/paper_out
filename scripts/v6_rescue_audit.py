"""Independently verify both command resolutions for newly attempted analytic branches."""
import argparse
import multiprocessing as mp
import time

import numpy as np
import v54_audit
import v6_audit
from v54_geometry import Geometry
from v5_containment import ContainmentScene
from v5_common import ROOT,load,read,sha,write
from v6_audit import intervals,validate_dense
from v6_common import OUT,Target,specification,task_population


def verify(row,pr):
    t=row["task"]
    folder=OUT/"rescue"/t
    target=Target(row,spec["tools"])
    f=ROOT/pr["command"]
    assert sha(f)==pr["command_sha256"]
    x=load(f)
    m=validate_dense(target,x)
    assert m["passed"]
    dense=intervals(x,folder/"dense",t+"_analytic_dense",contain=True)
    if not dense["passed"]:
        return reject_dense(t,pr,dense)
    coarse=intervals(dict(x,q=x["q"][x["node_indices"]]),folder/"coarse",t+"_analytic_coarse",contain=True)
    r=dict(task=t,pose=m,geometry=dense,coarse=coarse,passed=dense["passed"] and coarse["passed"],
           command=pr["command"],command_sha256=pr["command_sha256"],method=pr["method"],states=len(x["q"]))
    write(folder/"result.json",r)
    return t,r["passed"]


def reject_dense(task,plan,dense):
    folder=OUT/"rescue"/task
    command=ROOT/plan["command"]
    assert sha(command)==plan["command_sha256"]
    proposed=load(command)
    checked=load(folder/"dense"/"command.npz")
    assert np.array_equal(proposed["q"],checked["q"]) and np.array_equal(proposed["T_C_B0"],checked["T_C_B0"])
    arm=folder/"dense"/"arm"
    assert sha(arm/"queries.npz")==dense["arm_queries_sha256"]
    assert sha(folder/"dense"/"gun_queries.npz")==dense["gun_queries_sha256"]
    budget=read(arm/"summary.json")["offline_interval_budget"]
    reason=("dense_interval_budget_exhausted" if budget["budget_limited_leaves"]
            else "dense_geometry_rejected")
    write(folder/"result.json",dict(task=task,passed=False,attempted=True,reason=reason,
          geometry=dense,command=plan["command"],command_sha256=plan["command_sha256"],states=len(proposed["q"])))
    return task,False


def main():
    global spec
    p=argparse.ArgumentParser()
    p.add_argument("--workers",type=int,default=6)
    args=p.parse_args()
    spec=specification()
    todo={r["task"]:r for r in task_population()}
    jobs={}
    pool=None
    try:
        while todo or jobs:
            for t,row in list(todo.items()):
                f=OUT/"rescue"/t/"plan.json"
                result=f.with_name("result.json")
                if result.exists():
                    del todo[t]
                elif f.exists():
                    r=read(f)
                    if r.get("geometry_precheck"):
                        cached=f.parent/"dense"/"result.json"
                        dense=read(cached) if cached.exists() else None
                        if dense is not None and not dense["passed"]:
                            print(*reject_dense(t,r,dense),flush=True)
                        else:
                            if pool is None:
                                v6_audit.geo=Geometry()
                                v54_audit.geometry=v6_audit.geo
                                v6_audit.inc=ContainmentScene()
                                pool=mp.get_context("fork").Pool(args.workers)
                            jobs[t]=pool.apply_async(verify,(row,r))
                    else:
                        write(result,dict(task=t,passed=False,attempted=r["attempted"],
                                          reason=r.get("reason","analytic_planner_no_path")))
                    del todo[t]
            for t,x in list(jobs.items()):
                if x.ready():
                    print(*x.get(),flush=True)
                    del jobs[t]
            if todo or jobs:
                time.sleep(3)
    finally:
        if pool is not None:
            pool.close()
            pool.join()
    write(OUT/"rescue_done.json",dict(tasks=162))

if __name__=="__main__":
    main()
