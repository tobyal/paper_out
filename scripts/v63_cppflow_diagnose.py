"""Report the native JRL self-collision gate on the fixed pilot cohort."""
import argparse
from pathlib import Path

import torch
from jrl.utils import set_seed

from v5_common import read, write
from v6_common import Target
from v63_cppflow import Native


def diagnose(out, pilot):
    manifest=read(out/"input.json")
    settings=manifest["settings"]
    tasks={r["task"] for r in read(pilot/"input.json")["tasks"]}
    rows=[r for r in manifest["tasks"] if r["task"] in tasks]
    assert len(rows)==len(tasks)==6
    models={}
    result=[]
    k=settings["B1"]["k"]
    for row in rows:
        target=Target(row,manifest["tools"])
        robot_name=row["robot"]
        if robot_name not in models:
            models[robot_name]=Native(out,manifest,target)
        native=models[robot_name]
        target.configure(native.robot)
        set_seed(settings["seed"])
        poses=torch.as_tensor(target.flange,dtype=torch.float32)
        latents=native.planner._sample_latents(k,target.n)
        q=torch.cat(native.planner._get_k_ikflow_qpaths(poses,latents,k))
        with torch.inference_mode():
            hits=(native.robot.self_collision_distances(q)<0).detach().cpu().numpy()
        pairs=zip(native.robot._collision_idx0.tolist(),native.robot._collision_idx1.tolist())
        ranking=sorted(zip(pairs,hits.sum(axis=0).tolist()),key=lambda x:-x[1])
        result.append(dict(task=target.task,nodes=target.n,candidates=len(q),colliding=int(hits.any(axis=1).sum()),
                           pairs=[dict(link_index_a=i,link_index_b=j,count=v) for (i,j),v in ranking]))
    return result


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--b1",required=True,type=Path)
    parser.add_argument("--pilot",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    a=parser.parse_args()
    assert not a.output.exists()
    write(a.output,diagnose(a.b1.resolve(),a.pilot.resolve()))
