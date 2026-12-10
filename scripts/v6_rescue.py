"""Re-run cached-rail analytic branches only after the learned V6 stages fail."""
import argparse
import time

from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.robot import SerialRobot, jrl_robot
from v53_plan import run
from v5_common import read, write
from v6_common import OUT, URDF, Target, specification, task_population


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--shard",type=int,default=0)
    parser.add_argument("--shards",type=int,default=1)
    args=parser.parse_args()
    spec=specification()
    scene=None
    pending=[r for i,r in enumerate(task_population()) if i%args.shards==args.shard]
    while pending:
        remaining=[]
        for row in pending:
            t=row["task"]
            d=OUT/"rescue"/t/"plan.json"
            upstream=OUT/"audit"/t/"result.json"
            if d.exists():
                continue
            if not upstream.exists():
                remaining.append(row)
                continue
            auditor=read(upstream)
            diagnostics=read(OUT/"e3"/t/"result.json")
            if auditor["selected"]:
                r=dict(task=t,attempted=False,reason="core_fully_verified")
            elif diagnostics["gun_pose_bound_failed_nodes"]:
                r=dict(task=t,attempted=False,reason="strict_gun_bound",
                       failed_layers=diagnostics["gun_pose_bound_failed_nodes"])
            else:
                target=Target(row,spec["tools"])
                if scene is None:
                    serial=SerialRobot(URDF)
                    robot=jrl_robot(URDF)
                    scene=ClearanceScene(robot,target.base,.020)
                r=run(scene,serial,row,"strict180",target.tool,"full",root=OUT/"rescue")
                r["attempted"]=True
                if r["geometry_precheck"]:
                    p=OUT/"rescue/plan/strict180"/t/"command.npz"
                    r["command"]=p.relative_to(OUT.parents[1]).as_posix()
            write(d,r)
            print(t,r.get("reason",r.get("geometry_precheck")),r.get("seconds"),flush=True)
        pending=remaining
        if pending:
            time.sleep(3)
    write(OUT/f"rescue_plan_done_{args.shard}.json",dict(shard=args.shard,shards=args.shards))

if __name__=="__main__":
    main()
