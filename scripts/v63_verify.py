"""Independently verify native trajectories without altering their joint curves."""
import argparse
from functools import partial
import multiprocessing as mp
import os
from pathlib import Path
import subprocess

import numpy as np

from industrial_cppflow.geometry import angular_distance, tool_poses
from v5_audit_global import audit as arm_audit
from v5_common import ROOT, load, read, sha, write
from v5_containment import ContainmentScene
import v54_audit
from v54_geometry import Geometry, interpolate
from v54_mount import check_mount
from v54_replay_assets import task as queue_item
from v55_results import measure
import v6_audit
from v6_common import SCALE, Target
from v62_timing import Span, clock, flush, journaled, mark
from v63_assets import JOINTS


GUN = ROOT/"results/v55/isaac_gun.npz"
ISAAC = "/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh"


def sample(target,q):
    # Subdivide the native linear joint curve. No interpolation step moves any
    # of the original joints or applies an IK/TCP projection.
    increments=np.r_[.0018,np.repeat(np.deg2rad(.45),6)]
    steps=np.maximum(1,np.ceil((abs(np.diff(q,axis=0))/increments).max(axis=1)).astype(int))
    boundaries=np.r_[0,np.cumsum(steps)]
    mapping=np.array([(i,a/k) for i,k in enumerate(steps) for a in range(k)]
                     +[(len(q)-2,1.)])
    j=mapping[:,0].astype(int)
    a=mapping[:,1,None]
    dense=(1-a)*q[j]+a*q[j+1]
    assert np.array_equal(dense[boundaries],q)
    nominal=np.array([interpolate(target.tcp,k,t) for k,t in zip(j,a[:,0])])
    return dict(target.command(dense,geo.scene.robot.fk(dense)),joint_names=np.asarray(JOINTS),
                nominal_tcp_target=nominal,sample_mapping=mapping,node_indices=boundaries)


def min_margin(c, kind):
    return min(c[kind+"_source_lower_mm"],c[kind+"_lod_lower_mm"])


@journaled
def audit_item(item):
    row, method, folder, queued=item
    f=folder/"result.json"
    report=read(f)
    t=Target(row,manifest["tools"])
    assert report["target_sha256"]==row["target_sha256"]
    native=folder/"native_path.npz"
    assert sha(native)==report["path_sha256"]
    q=load(native)["q"]
    assert q.shape==(t.n,7) and np.isfinite(q).all()
    result=dict(method=method,task=t.task,checks={},passed=False,native_path_sha256=sha(native))
    with Span(t.task,method,"independent_geometry",role="envelope",queued=queued) as observation:
        limits=geo.scene.robot.limits.copy()
        limits[0]=t.rail
        steps=abs(np.diff(q,axis=0)).max(axis=0)
        domain=bool(((q>=limits[:,0])&(q<=limits[:,1])).all())
        coarse_tcp=tool_poses(geo.scene.robot.fk(q),t.tool)
        result.update(rail_step_mm=float(1000*steps[0]),joint_step_deg=float(np.rad2deg(steps[1:]).max()),
                      joint_limits_pass=domain,coarse_continuity_pass=bool((steps<=SCALE).all()),
                      coarse_position_mm=float((np.linalg.norm(coarse_tcp[:,:3]-t.tcp[:,:3],axis=1)*1000).max()),
                      coarse_rotation_deg=float(np.rad2deg(angular_distance(coarse_tcp[:,3:],t.tcp[:,3:])).max()))
        audit=folder/"audit"
        audit.mkdir()
        coarse=t.command(q,geo.scene.robot.fk(q))
        with Span(t.task,method,"geometry_nodes",states=len(q)) as e:
            result["nodes"]=v6_audit.nodes(coarse,audit)
            e.result(result["nodes"]["passed"],states=len(q))
        if domain:
            with Span(t.task,method,"no_repair_sampling",nodes=t.n) as e:
                dense=sample(t,q)
                e.result(True,states=len(dense["q"]))
            with Span(t.task,method,"audit_tcp",states=len(dense["q"])) as e:
                result["dense_pose"]=v6_audit.validate_dense(t,dense)
                e.result(result["dense_pose"]["passed"],**{
                    k:v for k,v in result["dense_pose"].items() if k!="passed"})
            destination=audit/"dense"
            destination.mkdir()
            command=destination/"command.npz"
            np.savez_compressed(command,**dense)
            result.update(command=command.relative_to(ROOT).as_posix(),command_sha256=sha(command))
            if result["nodes"]["passed"]:
                # A violating coarse state already disproves continuous safety.
                # Otherwise, certify both partitions, even if TCP has failed.
                for label,cmd in (("coarse",coarse),("dense",dense)):
                    with Span(t.task,method,"geometry_interval",level=label,states=len(cmd["q"])) as e:
                        check=v6_audit.intervals(cmd,audit/label,t.task+"_"+method+"_"+label,
                                                  contain=True,mount=mount["passed"])
                        result["checks"][label]=check
                        e.result(check["passed"],arm_queries=check["arm_queries"],gun_queries=check["gun_queries"])
                    if not check["passed"]:
                        break
        reasons=[]
        if not domain:
            reasons.append("joint_limits")
        if not result["coarse_continuity_pass"]:
            reasons.append("reference_continuity")
        pose=result.get("dense_pose")
        if (pose and (pose["position_mm"]>.1 or pose["rotation_deg"]>.1)):
            reasons.append("dense_tcp_tracking")
        if not result["nodes"]["passed"]:
            reasons.append("mesh_nodes")
        if any(not c["passed"] for c in result["checks"].values()):
            reasons.append("mesh_interval")
        result["passed"]=bool(pose and pose["passed"] and len(result["checks"])==2
                              and all(x["passed"] for x in result["checks"].values()))
        result["failures"]=reasons
        stamp=clock()
        result.update(complete_epoch_ns=stamp[0],complete_mono_ns=stamp[1])
        write(folder/"verification.json",result)
        observation.result(result["passed"],certificates=len(result["checks"]))
    mark(t.task,method,"audit_completed",at=stamp,passed=result["passed"],failures=reasons)
    print(method,t.task,result["passed"],reasons,flush=True)
    return result


def verify(out, workers, phase=None):
    global manifest, geo, mount
    manifest=read(out/"input.json")
    campaign=read(out/"campaign.json")
    methods=[phase] if phase else campaign["methods"]
    stamp=clock()
    work=[]
    for method in methods:
        for row in manifest["tasks"]:
            folder=out/method/"tasks"/row["task"]
            p=folder/"result.json"
            if not p.exists():
                raise FileNotFoundError(p)
            if read(p)["status"]=="returned":
                work.append((row,method,folder,stamp[1]))
            else:
                write(folder/"verification.json",dict(task=row["task"],method=method,
                      passed=False,failures=["no_native_output"],geometric_state="inapplicable"))
    write(out/"verification_started.json",dict(epoch_ns=stamp[0],monotonic_ns=stamp[1],eligible=len(work)))
    if not work:
        write(out/"verification_end.json",dict(eligible=0,geometry_passed=0,simulated=0))
        return
    with Span(None,"batch","audit_geometry_setup"):
        geo=Geometry()
        mount=check_mount(geo)
        assert mount["passed"]
        write(out/"mount_check.json",mount)
        v6_audit.geo=v54_audit.geometry=geo
        v6_audit.inc=ContainmentScene()
        cfg=manifest["settings"]
        v6_audit.arm_audit=partial(arm_audit,max_seconds=cfg["independent_audit_budget_s"],
                                   max_queries=cfg["independent_audit_queries"])
    flush()
    with mp.get_context("fork").Pool(min(workers,len(work))) as pool:
        results=list(pool.imap_unordered(audit_item,work))
    accepted=[r for r in results if r["passed"]]
    if accepted:
        queue=[]
        for r in accepted:
            method,t=r["method"],r["task"]
            item=queue_item(method+"__"+t,r["command"],out/method/"isaac"/t)
            assert item["reference_sha256"]==r["command_sha256"]
            item.update(trace_stage=method,trace_key="native",queued_mono_ns=clock()[1])
            queue.append(item)
        queue_file=out/"replay_queue.json"
        session=out/"isaac_session"
        write(queue_file,dict(tasks=queue,complete=True))
        env=dict(os.environ,CUDA_VISIBLE_DEVICES="0",ACCEPT_EULA="Y",PRIVACY_CONSENT="Y")
        with (out/"isaac.log").open("wb") as log:
            run=subprocess.run([os.environ.get("ISAAC_PYTHON",ISAAC),"scripts/v55_isaac.py",
                                "--queue",str(queue_file),"--session",str(session)],env=env,
                               stdout=log,stderr=subprocess.STDOUT)
        assert run.returncode==0 and read(session/"completed.json")["tasks"]==len(accepted)
        asset=dict(**load(GUN),sha=sha(GUN))
        implementation=sha(ROOT/"scripts/v55_isaac.py")
        for r in accepted:
            method,t=r["method"],r["task"]
            directory=out/method/"isaac"/t
            m=measure(r["command"],directory,r["command_sha256"],asset,implementation)
            write(out/method/"tasks"/t/"simulation.json",m)
    write(out/"verification_end.json",dict(eligible=len(work),geometry_passed=len(accepted),
                                           simulated=len(accepted)))
    flush()


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--workers",type=int,default=23)
    parser.add_argument("--method",choices=("B1","B2","B3"))
    a=parser.parse_args()
    verify(a.output.resolve(),a.workers,a.method)
