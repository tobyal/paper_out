"""Independent FCL for E3 and E4, with containment on the final dense commands."""
import argparse
import multiprocessing as mp
import time

import numpy as np
import v54_audit
from industrial_cppflow.geometry import angular_distance, tool_poses
from v5_audit_global import audit as arm_audit
from v5_common import ROOT, clear, load, read, sha, write
from v5_containment import ContainmentScene
from v54_geometry import Geometry, interpolate
from v6_common import OUT, SCALE, V54, Target, specification, task_population

ORDER=("G2","G1","G0","bounded","base")


def minimum(x):
    return float(np.min(x)*1000)


def nodes(cmd,folder):
    geo.base(cmd["T_C_B0"])
    q=cmd["q"]
    then=time.perf_counter()
    body=[]
    hits=[]
    gun=[]
    for x in q:
        d,h=geo.scene.query(x)
        g,s=geo.state(x)
        body.append(d);hits.append(h);gun.append(np.r_[g,s])
    b=np.array(body);g=np.array(gun);h=np.array(hits)
    out=folder/"node_queries.npz"
    np.savez_compressed(out,q=q,body_distances_m=b,body_hits=h,gun_distances_m=g)
    return dict(arm_source_mm=minimum(b[:,:21]),arm_lod_mm=minimum(b[:,21:42]),
                arm_self_mm=minimum(b[:,42:]),gun_source_mm=minimum(g[:,:3]),gun_lod_mm=minimum(g[:,3:6]),
                gun_self_mm=minimum(g[:,6:]),queries=len(q),seconds=time.perf_counter()-then,sha256=sha(out),
                passed=bool(not h.any() and b[:,:42].min()>.020 and b[:,42:].min()>0
                            and g[:,:6].min()>.020 and g[:,6:].min()>0))


def intervals(cmd,folder,key,contain=False,*,mount=None):
    then=time.perf_counter()
    folder.mkdir(parents=True,exist_ok=True)
    path=folder/"command.npz"
    if not path.exists():
        np.savez_compressed(path,q=cmd["q"],T_C_B0=cmd["T_C_B0"])
    else:
        old=load(path)
        assert np.array_equal(old["q"],cmd["q"]) and np.array_equal(old["T_C_B0"],cmd["T_C_B0"])
    ident=dict(key=key,sha256=sha(path),path=path.relative_to(ROOT).as_posix(),implementation_sha256=sha(__file__))
    arm=arm_audit(geo.scene,cmd,folder/"arm",ident)
    arm_pass=clear(arm) and arm["unresolved_leaves"]==0
    gun,samples=v54_audit.audit(cmd)
    file=folder/"gun_queries.npz"
    np.savez_compressed(file,samples=samples)
    gun_surface_valid=not any(gun["hit_queries"]) and not gun["unresolved"]
    fn=inc.audit(folder/"arm",folder/"inclusion") if contain and arm_pass and gun_surface_valid and min(gun["lower_mm"][:6])>20.0 and min(gun["lower_mm"][6:])>0 else None
    if mount is None:
        mount=read(V54/"mount_detail.json")["passed"]
    passed=bool(arm_pass and gun_surface_valid and mount and min(gun["lower_mm"][:6])>20.0
                and min(gun["lower_mm"][6:])>0 and (not contain or (fn is not None and fn["passed"])))
    result=dict(arm_pass=bool(arm_pass),arm_unresolved=arm["unresolved_leaves"],
                arm_source_lower_mm=arm["results"]["source"]["interval_lower_mm"],
                arm_lod_lower_mm=arm["results"]["lod"]["interval_lower_mm"],
                arm_self_lower_mm=arm["results"]["self"]["interval_lower_mm"],
                gun_source_lower_mm=min(gun["lower_mm"][:3]),gun_lod_lower_mm=min(gun["lower_mm"][3:6]),
                gun_self_lower_mm=min(gun["lower_mm"][6:]),gun_queries_sha256=sha(file),
                arm_queries_sha256=arm["query_sha256"],gun_unresolved=gun["unresolved"],mount_pass=mount,
                gun_hits=gun["hit_queries"],arm_queries=arm["queries"],gun_queries=gun["queries"],
                containment_pass=None if fn is None else fn["passed"],seconds=time.perf_counter()-then,passed=passed)
    write(folder/"result.json",result)
    return result


def validate_dense(target,cmd):
    q=cmd["q"]
    robot=geo.scene.robot
    limits=robot.limits.copy()
    limits[0]=target.rail
    assert np.array_equal(cmd["T_C_B0"],target.base) and np.array_equal(cmd["T_C_O"],target.data["T_C_O"])
    assert str(cmd["source_target_sha256"])==target.row["target_sha256"]
    assert np.array_equal(cmd["T_F_TCP"],target.tool)
    ref=np.array([interpolate(target.tcp,int(j),a) for j,a in cmd["sample_mapping"]])
    np.testing.assert_allclose(ref[:,:3],cmd["nominal_tcp_target"][:,:3],rtol=0,atol=1e-10)
    assert angular_distance(ref[:,3:],cmd["nominal_tcp_target"][:,3:]).max()<1e-8
    pose=tool_poses(robot.fk(q),target.tool)
    linear=float(np.linalg.norm(pose[:,:3]-ref[:,:3],axis=1).max()*1000)
    angular=float(np.rad2deg(angular_distance(pose[:,3:],ref[:,3:])).max())
    return dict(passed=bool(linear<=.1 and angular<=.1 and ((q>=limits[:,0])&(q<=limits[:,1])).all()
                         and (abs(np.diff(q,axis=0))<=np.r_[.002,np.repeat(np.deg2rad(.5),6)]).all()
                         and (abs(np.diff(q[cmd["node_indices"]],axis=0))<=SCALE).all()),
                position_mm=linear,rotation_deg=angular,states=len(q))


def check_nodes(folder,cmd):
    f=folder/"nodes.json"
    if f.exists():
        result=read(f)
        assert sha(folder/"node_queries.npz")==result["sha256"]
        assert np.array_equal(load(folder/"node_queries.npz")["q"],cmd["q"])
        return result
    result=nodes(cmd,folder)
    write(f,result)
    return result


def audit_task(row):
    task=row["task"]
    target=Target(row,spec["tools"])
    src=OUT/"e3"/task
    s=read(src/"result.json")
    destination=OUT/"audit"/task
    result=dict(task=task,source_sha256=sha(src/"result.json"),configs={},selected=None)
    distinct=[]
    known={}
    for key in ORDER[:3]:
        status=s["configs"][key]
        if not status["path"]:
            continue
        path=src/(key+".npz")
        assert sha(path)==status["path_sha256"]
        x=load(path)
        same=next((k for k,p in distinct if np.array_equal(x["q"],p)),None)
        if same is not None:
            prior=known[same].copy()
            prior.update(duplicate_of=same,incremental_node_seconds=0.)
        else:
            distinct.append((key,x["q"]))
            folder=destination/key
            folder.mkdir(parents=True,exist_ok=True)
            n=check_nodes(folder,x)
            prior=dict(nodes=n,incremental_node_seconds=n["seconds"])
        known[key]=prior
        result["configs"][key]=prior
    # Audit densified candidates in contribution order. First proved command is used.
    for key in ORDER:
        status=s["configs"][key]
        prepare=s["dense"].get(key,{})
        if not status["kinematic_success"] or (key!="G2" and not prepare.get("projection")):
            continue
        folder=destination/key
        path=src/(key+".npz")
        assert sha(path)==status["path_sha256"]
        x=load(path)
        record=result["configs"].setdefault(key,{})
        if "nodes" not in record:
            folder.mkdir(parents=True,exist_ok=True)
            record["nodes"]=check_nodes(folder,x)
        if not record["nodes"]["passed"]:
            continue
        record["coarse"]=intervals(x,folder/"coarse",task+"_"+key+"_coarse",contain=True)
        if not record["coarse"]["passed"] or not prepare.get("projection"):
            continue
        item=s["dense"][key]
        x=load(ROOT/item["command"])
        assert sha(ROOT/item["command"])==item["sha256"]
        assert np.array_equal(x["q"][x["node_indices"]],load(src/(key+".npz"))["q"])
        result["configs"][key]["dense_pose"]=validate_dense(target,x)
        if not result["configs"][key]["dense_pose"]["passed"]:
            continue
        closure=intervals(x,destination/key/"dense",task+"_"+key+"_dense",contain=True)
        result["configs"][key]["dense"]=closure
        if closure["passed"]:
            result["selected"]=dict(**item,origin=key,geometry=closure)
            break
    write(destination/"result.json",result)
    print("FCL",task,"coarse",{k:v.get("coarse",{}).get("passed") for k,v in known.items()},
          "selected",None if result["selected"] is None else result["selected"]["origin"],flush=True)
    return task


def main():
    global geo,inc,spec
    parser=argparse.ArgumentParser()
    parser.add_argument("--workers",type=int,default=16)
    parser.add_argument("--only",nargs="+")
    a=parser.parse_args()
    spec=specification()
    geo=Geometry()
    inc=ContainmentScene()
    v54_audit.geometry=geo
    todo={r["task"]:r for r in task_population() if not a.only or r["task"] in a.only}
    jobs={}
    with mp.get_context("fork").Pool(a.workers) as pool:
        while todo or jobs:
            for t,row in list(todo.items()):
                if (OUT/"audit"/t/"result.json").exists():
                    del todo[t]
                elif len(jobs)<a.workers*2 and (OUT/"e3"/t/"result.json").exists():
                    jobs[t]=pool.apply_async(audit_task,(row,))
                    del todo[t]
            for t,job in list(jobs.items()):
                if job.ready():
                    job.get()
                    del jobs[t]
            if todo or jobs:
                time.sleep(3)
    if not a.only:
        write(OUT/"audit_done.json",dict(tasks=162,workers=a.workers))

if __name__=="__main__":
    main()
