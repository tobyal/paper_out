"""Shared-pool geometry qualification, cached DP and strict-path preparation."""
import argparse
import time

import numpy as np

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.robot import SerialRobot, jrl_robot
from industrial_cppflow.upstream_adapter import physical_dp
from v5_common import ROOT, load, read, sha, write
from v51_cached_graph import search
from v52_local import setup_base
from v53_plan import dense_path
from v6_common import CLEARANCE, MESH_K, OUT, SCALE, URDF, V54, Target, specification, task_population
from v6_e1 import fence, independent, scalars, tensor
from v6_e2 import refine


class WholeGun:
    """Apply the frozen CAD registration to the URDF end link in the same scene."""
    def __init__(self, scene):
        from klampt import Geometry3D, TriangleMesh
        d=load(V54/"isaac_gun.npz")
        self.scene=scene
        self.rig=d["registration"]
        mesh=TriangleMesh()
        mesh.setVertices(d["vertices_m"])
        mesh.setIndices(d["triangles"].astype(np.int32))
        self.gun=Geometry3D()
        self.gun.setTriangleMesh(mesh)
        self.flange=scene.robot._klampt_robot.link("flange")
        self.arm=[scene.robot._klampt_robot.link(n) for n in scene.names[:-1]]
        self.cars=scene.geometries+scene.lod
        self.vertices=d["vertices_m"]

    def bind(self,target):
        setup_base(self.scene,target.base)
        p=V54/"fixed"/target.task/"180_0_0_0.json"
        f=read(p)
        assert f["tool"]==target.tool_id and f["nodes"]==target.n
        assert (f["distance_mm"],f["spin_deg"],f["tilt_deg"],f["drag_deg"])==(180,0,0,0)
        reg=np.linalg.inv(target.tool)@self.rig
        r=np.linalg.norm(self.vertices@reg[:3,:3].T+reg[:3,3],axis=1).max()
        # Rigid gun displacement for any TCP accepted by the unchanged tolerance.
        self.slack=.0001+2*r*np.sin(np.deg2rad(.1)/2)+1e-8
        self.exact=np.array(f["node_minima_mm"])*.001
        return sha(p)

    def gun_state(self,q,env=True):
        self.scene.robot.set_klampt_robot_config(q)
        R,t=self.flange.getTransform()
        R=np.array(R).reshape(3,3,order="F")
        self.gun.setCurrentTransform((R@self.rig[:3,:3]).T.ravel().tolist(),
                                     (R@self.rig[:3,3]+t).tolist())
        if any(self.gun.collides(link.geometry()) for link in self.arm):
            return "gun_self"
        if env and any(self.gun.withinDistance(g,CLEARANCE+1e-9) for g in self.cars):
            return "gun_environment"
        return "clear"

    def point(self,q,j=None):
        if j is not None and self.exact[j]+self.slack<=CLEARANCE:
            return "gun_pose_bound"
        arm_self,arm_env,_=self.scene.state(q)
        if arm_self:
            return "arm_self"
        if arm_env:
            return "arm_environment"
        env=j is None or self.exact[j]-self.slack<=CLEARANCE
        return self.gun_state(q,env)

    def mask(self,q,eligible,deadline=None):
        yes=np.zeros(eligible.shape,bool)
        counts={}
        before=time.perf_counter()
        for i,j in np.argwhere(eligible.T):
            if deadline is not None and time.perf_counter()>=deadline:
                break
            status=self.point(q[j,i],i)
            yes[j,i]=status=="clear"
            counts[status]=counts.get(status,0)+1
        return yes,dict(seconds=time.perf_counter()-before,tests=counts,checked=sum(counts.values()),
                        eligible=int(eligible.sum()),missing_layers=int((~yes.any(0)).sum()))


def select_dp(robot,q,valid):
    if not valid.any(0).all():
        return None
    x=tensor(q)
    zero=x.new_zeros(valid.shape)
    blocked=tensor(~valid)*100000
    return physical_dp(robot,x,zero,blocked).cpu().numpy()


def fraction(x):
    return float(np.max(abs(np.diff(x,axis=0))/SCALE)) if len(x)>1 else 0.


def match_time(start):
    fence()
    return time.perf_counter()-start


def work(row,spec,robot,serial,whole):
    t=row["task"]
    out=OUT/"e3"/t
    out.mkdir(parents=True,exist_ok=True)
    source=OUT/"e2"/t/"bounded_tcp"
    manifest=read(source/"result.json")
    pool=source/"pool.npz"
    assert manifest["pool_sha256"]==sha(pool)
    target=Target(row,spec["tools"])
    limits=target.configure(robot)
    gun_ref_sha=whole.bind(target)
    raw=OUT/"e1"/t/"flow"/"shared.npz"
    assert sha(raw)==manifest["shared_sha256"]
    p=load(pool)
    q=p["q"]
    pose=p["eligible"]
    assert q.shape==(MESH_K,target.n,7) and pose.shape==q.shape[:2]
    result=dict(task=t,refined_pool_sha256=sha(pool),shared_sha256=sha(raw),gun_ref_sha256=gun_ref_sha,
                target_sha256=row["target_sha256"],nodes=target.n,configs={},
                gun_pose_bound_failed_nodes=int((whole.exact+whole.slack<=CLEARANCE).sum()),
                gun_exact_minimum_at_target_mm=float(whole.exact.min()*1000),
                gun_rigid_displacement_bound_mm=whole.slack*1000)
    saved={}

    def save(key,path,stage_seconds,other):
        record=dict(stage_seconds=stage_seconds,path=False,node_pass=False,kinematic_success=False,**other)
        if path is not None:
            f=out/(key+".npz")
            paths=np.asarray(path,dtype=float)
            np.savez_compressed(f,**target.command(paths,robot.forward_kinematics_klampt(paths)))
            m=scalars(independent(target,robot,limits,paths))
            check_start=time.perf_counter()
            failures=[(i,s) for i,s in enumerate(whole.point(x) for x in paths) if s!="clear"]
            record.update(path=True,kinematic_success=m["success"],node_pass=m["success"] and not failures,
                          path_sha256=sha(f),quality=m,step_ratio=fraction(path),node_failures=failures,
                          postcheck_seconds=time.perf_counter()-check_start)
            if record["node_pass"]:
                saved[key]=paths
        result["configs"][key]=record

    start=time.perf_counter()
    path0=select_dp(robot,q,pose)
    save("G0",path0,match_time(start),dict(pose_layers=int(pose.any(0).sum()),k=len(q)))
    mask,stat=whole.mask(q,pose)
    start=time.perf_counter()
    path1=select_dp(robot,q,mask)
    save("G1",path1,match_time(start),dict(qualification=stat,k=len(q)))
    start=time.perf_counter()
    deadline=start+50
    layers,ratio,path2=search(q,mask)
    added=None
    checks=None
    seconds=None
    if (ratio is None or ratio>1) and not result["gun_pose_bound_failed_nodes"]:
        then=time.perf_counter()
        extended=load(raw)["raw"][MESH_K:]
        added=refine(robot,target,extended,"bounded_tcp")
        eligible=target.pose_eligible(added,robot,limits)
        yes,checks=whole.mask(added,eligible,deadline)
        if time.perf_counter()<deadline:
            layers,ratio,path2=search(np.concatenate((q,added)),np.concatenate((mask,yes)))
        np.savez_compressed(out/"augmented.npz",q=added,eligible=eligible,geometry=yes)
        seconds=time.perf_counter()-then
    if time.perf_counter()>deadline:
        path2=None
        result["G2_budget_exhausted"]=True
    save("G2",path2,match_time(start),dict(cache_pool=True,layers=layers,bottleneck=ratio,
        augmentation_seconds=seconds,augmentation=checks,k=len(q)+(0 if added is None else len(added))))
    np.savez_compressed(out/"mask.npz",pose=pose,geometry=mask)
    # E4 records node-level evidence for the two LM stages before any analytic projection.
    for key,method in (("base","flange"),("bounded","bounded_tcp")):
        f=OUT/"e2"/t/method
        r=read(f/"result.json")
        assert sha(f/"path.npz")==r["path_sha256"]
        cmd=load(f/"path.npz")
        save(key,cmd["q"] if r["first_valid_s"] is not None else None,r["elapsed_s"],
             dict(first_valid_s=r["first_valid_s"],source_path_sha256=r["path_sha256"]))
    # Save shortlisted coarse paths and same-target projected trajectories for independent audits.
    prepared={}
    attempted={}
    ordered=("G2","G1","G0","bounded","base")
    for key in ordered:
        if key not in saved:
            continue
        coarse=saved[key]
        same=next((name for name,past in attempted.items() if np.array_equal(coarse,past)),None)
        if same:
            result["configs"][key]["duplicate_of"]=same
            continue
        attempted[key]=coarse
        start=time.perf_counter()
        dense=dense_path(coarse,target.tcp,target.tool,serial,limits,serial.joints[-1][2],whole.scene)
        if dense is None:
            prepared[key]=dict(projection=False,seconds=time.perf_counter()-start)
            continue
        f=out/(key+"_dense.npz")
        np.savez_compressed(f,**dense,joint_names=serial.names,T_F_TCP=target.tool,T_C_B0=target.base,
                            T_C_O=target.data["T_C_O"],source_target_sha256=row["target_sha256"])
        prepared[key]=dict(projection=True,command=f.relative_to(ROOT).as_posix(),sha256=sha(f),
                           states=len(dense["q"]),seconds=time.perf_counter()-start)
    result["dense"]=prepared
    write(out/"result.json",result)
    print(t,{k:(r["kinematic_success"],r["node_pass"]) for k,r in result["configs"].items()},
          "prepared",list(prepared),flush=True)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--shard",type=int,default=0)
    parser.add_argument("--shards",type=int,default=1)
    parser.add_argument("--only",nargs="+")
    args=parser.parse_args()
    spec=specification()
    serial=SerialRobot(URDF)
    robot=jrl_robot(URDF)
    tasks=[r for i,r in enumerate(task_population()) if i%args.shards==args.shard
           and (not args.only or r["task"] in args.only)]
    whole=None
    while tasks:
        pending=[]
        for row in tasks:
            t=row["task"]
            if not (OUT/"e2"/t/"result.json").exists():
                pending.append(row)
                continue
            if (OUT/"e3"/t/"result.json").exists():
                continue
            if whole is None:
                target=Target(row,spec["tools"])
                whole=WholeGun(ClearanceScene(robot,target.base,CLEARANCE))
            work(row,spec,robot,serial,whole)
        tasks=pending
        if tasks:
            time.sleep(3)
    if not args.only:
        write(OUT/f"e3_done_{args.shard}.json",dict(shard=args.shard,shards=args.shards))

if __name__=="__main__":
    main()
