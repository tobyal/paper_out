"""Thin adapter to the two shipped Tesseract Task Composer pipelines."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import traceback

from v62_timing import Span, clock, journaled, mark


JOINTS = ["external_axis", *(f"joint_{i}" for i in range(1, 7))]


def read(path):
    return json.loads(path.read_text())


def write(path, data):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False)+"\n")
    tmp.replace(path)


def timing(start, end):
    return dict(started_epoch_ns=start[0],started_mono_ns=start[1],
                ended_epoch_ns=end[0],ended_mono_ns=end[1],planner_seconds=(end[1]-start[1])/1e9)


@journaled
def native(row, method, settings, folder):
    import hashlib
    import numpy as np
    from tesseract_robotics.planning import (
        CartesianTarget, MotionProgram, Pose, Robot, TaskComposer,
        create_descartes_default_profiles,
    )
    from tesseract_robotics.collision import CollisionEvaluatorType
    from tesseract_robotics.motion_planners_trajopt import TrajOptOSQPSolverProfile
    from tesseract_robotics.task_composer_planning import MinLengthProfile
    from tesseract_robotics.planning.profiles.names import TRAJOPT_DEFAULT_NAMESPACE
    from tesseract_robotics.planning.profiles.trajopt import create_trajopt_profile_pair
    cfg=settings["Tesseract"]
    threads=cfg["native_threads"]
    pipeline=cfg["native_pipelines"][method]
    report=dict(task=row["task"],method=method,nodes=row["nodes"],
                target_sha256=row["target_sha256"],pipeline=pipeline)
    started=None
    try:
        with Span(row["task"],method,"native_setup",pipeline=pipeline) as span:
            model=Path(row["model"]).resolve()
            robot=Robot.from_files(model/"robot.urdf",model/"robot_rop.srdf")
            kin=robot.env.getKinematicGroup("rail_arm").getInverseKinematics().getSolverName()
            assert kin=="ROPInvKin" and robot.get_joint_names("rail_arm")==JOINTS, kin
            assert robot.env.getDiscreteContactManager() is not None
            data=np.load(row["nominal_targets"])
            limits=robot.get_joint_limits("rail_arm")
            q=[np.clip(0.,limits[j]["lower"],limits[j]["upper"]) for j in JOINTS]
            robot.set_joints(q,joint_names=JOINTS)
            program=MotionProgram("rail_arm",tcp_frame="tcp",working_frame="rail_base")
            for tcp in data["tcp"]:
                program.linear_to(CartesianTarget(Pose.from_xyz_quat(*tcp[:3],*tcp[[4,5,6,3]])))
            composer=TaskComposer.from_config(num_threads=threads)
            profiles=create_descartes_default_profiles(num_threads=threads)
            min_length=MinLengthProfile.from_yaml(f"min_length: {cfg['min_length']}")
            profiles.addProfile("MinLengthTask","DEFAULT",min_length)
            if method=="B3":
                # Select a built-in evaluator that supports the moving triangle
                # meshes. Continuous certification remains an independent check.
                composite,move=create_trajopt_profile_pair()
                for collision in (composite.collision_constraint_config,composite.collision_cost_config):
                    collision.collision_check_config.type=CollisionEvaluatorType.LVS_DISCRETE
                profiles.addProfile(TRAJOPT_DEFAULT_NAMESPACE,"DEFAULT",composite)
                profiles.addProfile(TRAJOPT_DEFAULT_NAMESPACE,"DEFAULT",move)
                solver=TrajOptOSQPSolverProfile()
                solver.opt_params.max_time=cfg["trajopt_solver_budget_s"]
                solver.opt_params.num_threads=threads
                profiles.addProfile(TRAJOPT_DEFAULT_NAMESPACE,"DEFAULT",solver)
            span.result(True,kinematics=kin)
        started=clock()
        write(folder/"native_start.json",dict(epoch_ns=started[0],monotonic_ns=started[1],pid=os.getpid()))
        with Span(row["task"],method,"native_planning",nodes=row["nodes"],pipeline=pipeline,
                  budget_s=settings["planner_budget_s"]) as span:
            result=composer.plan(robot,program,pipeline=pipeline,profiles=profiles)
            finished=clock()
            span.result(result.successful,paths=int(result.successful),states=len(result.trajectory))
        report.update(timing(started,finished),native_valid=bool(result.successful),message=result.message,
                      native_tasks=[dict(name=x.name,status=int(x.status_code),message=x.status_message,
                                         elapsed_s=float(x.elapsed_time)) for x in result.task_infos])
        if result.successful:
            path=np.array([[dict(zip(p.joint_names,p.positions))[j] for j in JOINTS]
                           for p in result.trajectory])
            if path.shape==(row["nodes"],7) and np.isfinite(path).all():
                report["status"]="returned"
                source=folder/"native_path.npz"
                np.savez_compressed(source,q=path)
                report["path_sha256"]=hashlib.sha256(source.read_bytes()).hexdigest()
            else:
                report.update(status="native_output_mapping",returned_nodes=len(path))
        else:
            report["status"]="native_no_path"
    except Exception as err:
        report.update(status="interface_error",message=str(err),error_type=type(err).__name__)
        if started is not None and "planner_seconds" not in report:
            report.update(timing(started,clock()))
        traceback.print_exc()
    write(folder/"result.json",report)
    mark(row["task"],method,"native_result",passed=report["status"]=="returned",status_detail=report["status"])


@journaled
def supervise(row, method, settings, folder, args):
    folder.mkdir(parents=True)
    launched=clock()
    with (folder/"native.log").open("w") as log:
        child=subprocess.Popen([sys.executable,"-u",__file__,"--output",str(args.output),
                                "--method",method,"--task",row["task"]],stdout=log,stderr=subprocess.STDOUT)
        start_file=folder/"native_start.json"
        hard_limit=settings["planner_budget_s"]
        native_start=None
        while child.poll() is None:
            if native_start is None and start_file.exists():
                value=read(start_file)
                native_start=value["epoch_ns"],value["monotonic_ns"]
            last=clock()
            since=last[1]-(native_start or launched)[1]
            if since>(hard_limit if native_start else 180)*1e9:
                child.kill()
                child.wait()
                break
            time.sleep(.05)
    final=folder/"result.json"
    if not final.exists():
        report=dict(task=row["task"],method=method,nodes=row["nodes"],target_sha256=row["target_sha256"],
                    status="timeout" if native_start and child.returncode==-9 else "interface_error",
                    message="Native call reached the external budget" if native_start and child.returncode==-9
                    else f"Native worker terminated with exit {child.returncode}",
                    process_exit=child.returncode)
        if native_start:
            report.update(timing(native_start,clock()))
        write(final,report)
    report=read(final)
    with Span(row["task"],method,"worker_elapsed",role="worker",pid_child=child.pid) as span:
        span.start=launched
        span.result(report["status"]=="returned",status_detail=report["status"])
    print(row["task"],report["status"],report.get("planner_seconds"),report.get("message",""),flush=True)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--method",choices=("B2","B3"),required=True)
    p.add_argument("--shard",type=int,default=0)
    p.add_argument("--shards",type=int,default=1)
    p.add_argument("--task")
    a=p.parse_args()
    spec=read(a.output/"input.json")
    folder=a.output/a.method/"tasks"
    if a.task:
        row=next(r for r in spec["tasks"] if r["task"]==a.task)
        native(row,a.method,spec["settings"],folder/row["task"])
    else:
        ordered=sorted(spec["tasks"],key=lambda row:(-row["nodes"],row["task"]))
        for row in ordered[a.shard::a.shards]:
            supervise(row,a.method,spec["settings"],folder/row["task"],a)
        write(a.output/a.method/f"done_{a.shard}.json",dict(shard=a.shard))


if __name__=="__main__":
    main()
