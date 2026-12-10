"""Bind V5.5 fallback evidence and replay the final V6 cohort in Isaac Sim."""
import argparse
import time

import numpy as np
from industrial_cppflow.geometry import angular_distance
from v54_geometry import interpolate
from v54_replay_assets import task as queue_item
from v55_results import measure
from v5_common import ROOT, clear, load, read, sha, write
from v6_common import OUT, V54, V55, Target, specification, task_population

PROCESS_VIDEO={"R12_W008","R22_W019"}
STRICT_VIDEO={"R11_W002","R22_W024"}


def frozen_versions():
    index={}
    for version in ("v54","v55"):
        for part in ("baseline","experiments"):
            path=ROOT/"deliveries"/f"{version}_{part}_20261210.manifest.json"
            if path.exists():
                index.update(read(path)["files"])
    return index


def verify_file(path,index,digest=None):
    observed=sha(path)
    name=path.relative_to(ROOT).as_posix()
    if name in index:
        assert index[name]==observed,name
    if digest is not None:
        assert observed==digest,name
    return observed


def old_geometry(folder,cmd,index,arm=None):
    q=cmd["q"]
    for key,expected in (("coarse",q[cmd["node_indices"]]),("dense",q)):
        a=folder/key
        p=a/"queries.npz"
        s=read(a/"summary.json")
        if arm:
            assert s["query_sha256"]==arm[key]["query_sha256"]
        verify_file(p,index,s["query_sha256"])
        evidence=load(p)
        assert clear(s) and not s["unresolved_leaves"] and not evidence["intersection"].any()
        assert np.array_equal(evidence["q"][evidence["node"]],expected)
        p=folder/(key+"_inclusion")/"summary.json"
        verify_file(p,index)
        i=read(p)
        assert i["identity"]["query_sha256"]==s["query_sha256"] and i["passed"]
    g=folder/"gun.json"
    verify_file(g,index)
    a=read(g)
    f=folder/"gun_queries.npz"
    assert min(a["lower_mm"][:6])>20 and min(a["lower_mm"][6:])>0 and not any(a["hit_queries"]) and not a["unresolved"]
    verify_file(f,index)
    assert a["states"]==len(q)
    return a


def history():
    index=frozen_versions()
    fixed=read(V54/"selections.json")["expanded_strict"]
    final=read(V55/"final_selection.json")["rows"]
    assert len(fixed)==len(final)==162
    source=OUT/"retained.json"
    marker=dict(v54=sha(V54/"selections.json"),v55=sha(V55/"final_selection.json"),gun=sha(V55/"isaac_gun.npz"))
    if source.exists():
        data=read(source)
        assert data["identity"]==marker
        return data["rows"]
    tools=specification()["tools"]
    rows={}
    for r in task_population():
        t=r["task"]
        target=Target(r,tools)
        a=final[t].copy()
        assert a["full"]
        # Prefer the frozen strict branch if both archives have qualifiable alternatives.
        if fixed[t]["full"] and a["command_sha256"]!=fixed[t]["digest"]:
            z=fixed[t]
            a=dict(task=t,command=z["command"],command_sha256=z["digest"],key=z["key"],method=z["method"],
                   strict_pose=True,full=True,distance_min_mm=180.,distance_max_mm=180.,mode="v54")
        command=ROOT/a["command"]
        verify_file(command,index,a["command_sha256"])
        cmd=load(command)
        assert str(cmd["source_target_sha256"])==r["target_sha256"]
        assert np.array_equal(cmd["T_C_B0"],target.base) and np.array_equal(cmd["T_C_O"],target.data["T_C_O"])
        d=np.array([interpolate(target.tcp,int(k),x) for k,x in cmd["sample_mapping"]])
        x=cmd.get("original_tcp_target",cmd["nominal_tcp_target"])
        assert np.max(abs(d[:,:3]-x[:,:3]))<1e-9 and angular_distance(d[:,3:],x[:,3:]).max()<1e-8
        assert np.max(abs(d[:,:3]-cmd["nominal_tcp_target"][:,:3]))<1e-9
        if a["strict_pose"]:
            assert np.array_equal(cmd["T_F_TCP"],target.tool)
        exp=(V54/"verified"/t/a["key"] if a["mode"]=="v54" else V55/"verification"/t/a["key"])
        p=exp/"result.json"
        verify_file(p,index)
        rec=read(p)
        assert rec.get("command_sha256",rec.get("digest"))==a["command_sha256"]
        g=old_geometry(exp,cmd,index,rec["arms"] if "arms" in rec else rec["arm"])
        a.update(gun_source_lower_mm=min(g["lower_mm"][:3]),gun_lod_lower_mm=min(g["lower_mm"][3:6]),
                 gun_self_lower_mm=min(g["lower_mm"][6:]),geometry_record=p.relative_to(ROOT).as_posix(),
                 geometry_record_sha256=sha(p),target_sha256=r["target_sha256"],states=len(cmd["q"]))
        ray_file=V54/"rays_adjusted"/t/(a["key"]+".json")
        if not a["strict_pose"] and "ray" not in a and ray_file.exists():
            a["ray"]=read(ray_file)
        rows[t]=a
    write(source,dict(identity=marker,rows=rows))
    return rows


def new_choice(task):
    p=OUT/"audit"/task/"result.json"
    if not p.exists():
        return None
    data=read(p)
    s=data["selected"]
    if not s:
        p=OUT/"rescue"/task/"result.json"
        if not p.exists():
            return None
        a=read(p)
        if not a["passed"]:
            return None
        s=dict(command=a["command"],sha256=a["command_sha256"],origin="analytic",states=a["states"],
               geometry=a["geometry"])
    g=s["geometry"]
    return dict(task=task,command=s["command"],command_sha256=s["sha256"],key=s["origin"],strict_pose=True,
                distance_min_mm=180.,distance_max_mm=180.,mode="v6",states=s["states"],
                geometry_record=p.relative_to(ROOT).as_posix(),geometry_record_sha256=sha(p),
                **{k:g[k] for k in ("gun_source_lower_mm","gun_lod_lower_mm","gun_self_lower_mm",
                                    "arm_source_lower_mm","arm_lod_lower_mm")})


def main():
    a=argparse.ArgumentParser()
    a.add_argument("--prepare",action="store_true")
    args=a.parse_args()
    tasks=task_population()
    archived=history()
    asset_path=V55/"isaac_gun.npz"
    assert sha(asset_path)==sha(V54/"isaac_gun.npz")
    asset=dict(**load(asset_path),sha=sha(asset_path))
    runner=sha(ROOT/"scripts/v55_isaac.py")
    path=OUT/"replay_queue.json"
    if not path.exists():
        write(path,dict(tasks=[],complete=False))
    if args.prepare:
        print("Preverified frozen full nominal geometry",len(archived),flush=True)
        return
    seen={x["task"]:x for x in read(path)["tasks"]}
    measured={}
    while len(measured)<len(tasks):
        for r in tasks:
            t=r["task"]
            if t in measured:
                continue
            audit_exists=(OUT/"audit"/t/"result.json").exists()
            core=read(OUT/"audit"/t/"result.json")["selected"] if audit_exists else None
            decided=audit_exists and (core or (OUT/"rescue"/t/"result.json").exists())
            if not decided and archived[t]["strict_pose"]:
                continue
            entries=[]
            if decided:
                candidate=new_choice(t)
                if candidate:
                    entries.append(candidate)
            entries.append(archived[t])
            for x in entries:
                role=(("strict_analytic" if x["key"]=="analytic" else "strict_new")
                      if x["mode"]=="v6" else "retained")
                dest=OUT/"isaac"/role/t
                key=role+"__"+t
                if key not in seen:
                    seen[key]=queue_item(key,x["command"],dest,(t in PROCESS_VIDEO and role=="retained")
                                         or (t in STRICT_VIDEO and x["strict_pose"]))
                    assert seen[key]["reference_sha256"]==x["command_sha256"]
                f=dest/"validation.json"
                if not f.exists():
                    break
                m=measure(x["command"],dest,x["command_sha256"],asset,runner)
                if m["isaac_pass"] and (not x["strict_pose"] or m["strict_pose"]):
                    if not decided:
                        break
                    origin=(("v6_analytic" if x["key"]=="analytic" else "v6_core")
                            if x["mode"]=="v6" else "process_adjusted" if not x["strict_pose"]
                            else "historical_analytic" if "analytic" in x["method"].lower() else "historical_flow")
                    measured[t]=dict(**{k:v for k,v in x.items() if k not in m},**m,origin=origin,role=role,
                                     validation_sha256=sha(f),geometry_pass=True)
                    print("REPLAY",t,origin,m["states"],m["isaac_position_mm"],flush=True)
                    break
                if role=="retained":
                    measured[t]=dict(**{k:v for k,v in x.items() if k not in m},**m,origin="retained_simulation_failed",
                                     role=role,validation_sha256=sha(f),geometry_pass=True)
        write(path,dict(tasks=list(seen.values()),complete=len(measured)==162))
        write(OUT/"selection_live.json",dict(rows=measured,complete=len(measured)==162))
        if len(measured)<len(tasks):
            time.sleep(3)
    write(OUT/"final_selection.json",dict(rows=measured,complete=True))


if __name__=="__main__":
    main()
