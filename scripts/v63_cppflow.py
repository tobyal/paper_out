"""Run official CppFlow on ABB using only model and input conversion."""
import argparse
from dataclasses import asdict
from pathlib import Path
import signal
import time

import numpy as np
import torch
from cppflow.data_types import Constraints, PlannerSettings, Problem
from cppflow.lm_hyper_parameters import ALT_LOSS_V2_1_DIFF
from cppflow.planners import CppFlowPlanner
from jrl.utils import set_seed
from klampt.math import so3
from klampt.model import create

from industrial_cppflow.learning import load_solver
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.upstream_adapter import make_sampler
from v5_common import read, sha, write
from v6_common import Target, URDF, WEIGHTS
from v62_timing import Span, clock, journaled, mark


def time_limit(signum, frame):
    raise TimeoutError("External planner ceiling reached")


class Native:
    def __init__(self, out, manifest, target):
        self.config=manifest["settings"]
        model=out/"models"
        device=torch.get_default_device()
        caps={k:None if x is None else torch.as_tensor(x,device=device,dtype=torch.float32)
              for k,x in read(model/"capsules.json").items()}
        self.robot=jrl_robot(model/"cppflow.urdf",caps)
        self.solver=load_solver(URDF,WEIGHTS,robot=self.robot)
        self.transform=np.linalg.inv(target.base)
        self.cuboids=[]
        self.world=[]
        self.poses=[]
        pad=.020
        for low,high in np.load(model/"obstacle_boxes.npy").reshape(-1,2,3):
            half=(high-low)/2+pad
            center=(low+high)/2
            tf=self.transform.copy()
            tf[:3,3]=self.transform[:3,:3]@center+self.transform[:3,3]
            self.cuboids.append(torch.as_tensor(np.r_[-half,half],device=device,dtype=torch.float32))
            self.poses.append(torch.as_tensor(tf,device=device,dtype=torch.float32))
            self.world.append(create.box(width=2*half[0],height=2*half[2],depth=2*half[1],
                  center=(0,0,0),t=tf[:3,3].tolist(),R=so3.from_ndarray(tf[:3,:3]),mass=1,
                  world=self.robot._klampt_world_model))
        self.robot.make_new_collision_checker()
        budget=self.config["planner_budget_s"]
        k=self.config["B1"]["k"]
        self.planner=object.__new__(CppFlowPlanner)
        self.planner.__dict__.update(make_sampler(self.solver,k,budget).__dict__)
        self.planner.set_settings(PlannerSettings(k=k,tmax_sec=budget,anytime_mode_enabled=self.config["B1"]["anytime"],
                 do_rerun_if_optimization_fails=self.config["B1"]["native_rerun"],verbosity=0))

    @journaled
    def solve(self, target, folder):
        folder.mkdir(parents=True,exist_ok=True)
        target.configure(self.robot)
        set_seed(self.config["seed"])
        problem=Problem(Constraints(.01,.1,7.,2.),
                        torch.as_tensor(target.flange,dtype=torch.float32),
                        None,self.robot,target.task,"V6.3 nominal",[],
                        self.poses,self.cuboids,self.world)
        status="not_run"
        report=dict(task=target.task,method="B1",target_sha256=target.row["target_sha256"],nodes=target.n)
        anchors=ALT_LOSS_V2_1_DIFF.n_virtual_configs
        ALT_LOSS_V2_1_DIFF.n_virtual_configs=min(anchors,(target.n-1)//2)
        started=clock()
        with Span(target.task,"B1","native_planning",nodes=target.n,
                  budget_s=self.config["planner_budget_s"],cuboids=len(self.cuboids)) as observe:
            signal.signal(signal.SIGALRM,time_limit)
            signal.setitimer(signal.ITIMER_REAL,self.config["planner_budget_s"]+4.)
            try:
                # The trained solver and official LM operate in the flange frame.
                result=self.planner.generate_plan(problem)
                q=np.asarray(result.plan.q_path.detach().cpu(),dtype=float)
                if q.shape!=(target.n,7) or not np.isfinite(q).all():
                    status="invalid_native_output"
                else:
                    status="returned"
                    path=folder/"native_path.npz"
                    np.savez_compressed(path,q=q)
                    report.update(path_sha256=sha(path),native_valid=bool(result.plan.is_valid),
                                  native_timing=asdict(result.timing),native_debug=result.debug_info)
            except TimeoutError as exc:
                status="timeout"
                report["message"]=str(exc)
            except AssertionError as exc:
                status="native_collision_saturation" if "too many env collisions" in str(exc) else "native_assertion"
                report["message"]=str(exc)
            except Exception as exc:
                status="native_collision_saturation" if "too many env collisions" in str(exc) else "interface_error"
                report.update(error_type=type(exc).__name__,message=str(exc))
            finally:
                signal.setitimer(signal.ITIMER_REAL,0.)
                ALT_LOSS_V2_1_DIFF.n_virtual_configs=anchors
            observe.result(status=="returned",paths=int(status=="returned"),status_detail=status)
        finish=clock()
        report.update(status=status,planner_seconds=(finish[1]-started[1])/1e9,
                      started_mono_ns=started[1],ended_mono_ns=finish[1],
                      started_epoch_ns=started[0],ended_epoch_ns=finish[0])
        write(folder/"result.json",report)
        mark(target.task,"B1","native_result",past_budget=report["planner_seconds"]>self.config["planner_budget_s"],
             passed=status=="returned",status_detail=status)
        print(target.task,status,round(report["planner_seconds"],3),report.get("message",""),flush=True)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--shard",type=int,default=0)
    parser.add_argument("--shards",type=int,default=1)
    a=parser.parse_args()
    out=a.output.resolve()
    cfg=read(out/"input.json")
    models={}
    for row in cfg["tasks"][a.shard::a.shards]:
        t=Target(row,cfg["tools"])
        if row["robot"] not in models:
            models[row["robot"]]=Native(out,cfg,t)
        models[row["robot"]].solve(t,out/"B1"/"tasks"/t.task)
    write(out/"B1"/f"done_{a.shard}.json",dict(shard=a.shard))


if __name__=="__main__":
    main()
