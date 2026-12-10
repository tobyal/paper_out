"""Apply the same post-solve 20 mm test to the first E1 solution from either method."""
import argparse
import multiprocessing as mp
import time

import v54_audit
import v6_audit
from v54_geometry import Geometry
from v5_common import load,read,sha,write
from v6_audit import check_nodes,intervals
from v6_common import OUT,task_population


def check(task,method):
    source=OUT/"e1"/task/method
    folder=OUT/"e1_geometry"/task/method
    r=read(source/"result.json")
    f=folder/"result.json"
    detail=dict(task=task,method=method,first_kinematic_s=r["first_valid_s"],
                first_candidate_has_full_intervals=False,source_sha256=sha(source/"result.json"))
    if r["kinematic_success"]:
        path=source/"path.npz"
        assert sha(path)==r["detail"]["path_sha256"]
        folder.mkdir(parents=True,exist_ok=True)
        x=load(path)
        detail["nodes"]=check_nodes(folder,x)
        if detail["nodes"]["passed"]:
            a=intervals(x,folder/"intervals",task+"_"+method,contain=False)
            detail.update(intervals=a,first_candidate_has_full_intervals=a["passed"])
            if a["passed"]:
                detail["first_candidate_plus_geometry_s"]=r["first_valid_s"]+detail["nodes"]["seconds"]+a["seconds"]
    write(f,detail)
    print(task,method,detail["first_candidate_has_full_intervals"],flush=True)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--workers",type=int,default=8)
    args=p.parse_args()
    v6_audit.geo=Geometry()
    v54_audit.geometry=v6_audit.geo
    todo={(row["task"],method) for row in task_population() for method in ("flow","numeric")}
    jobs={}
    with mp.get_context("fork").Pool(args.workers) as pool:
        while todo or jobs:
            for t,method in sorted(todo):
                key=(t,method)
                if (OUT/"e1_geometry"/t/method/"result.json").exists():
                    todo.remove(key)
                elif len(jobs)<args.workers*2 and (OUT/"e1"/t/method/"result.json").exists():
                    jobs[key]=pool.apply_async(check,key)
                    todo.remove(key)
            for key,job in list(jobs.items()):
                if job.ready():
                    job.get()
                    del jobs[key]
            if todo or jobs:
                time.sleep(3)
    write(OUT/"e1_geometry_done.json",dict(tasks=162,methods=2))

if __name__=="__main__":
    main()
