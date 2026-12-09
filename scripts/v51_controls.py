"""Independent positive/negative checks for the diagnostic graph and rail inversion."""
from itertools import product
import numpy as np
from v51_cached_graph import NEW, inputs, search, SCALE
from v51_rail_probe import solutions
from v5_common import ROOT,write,sha
from industrial_cppflow.geometry import pose_matrix
from industrial_cppflow.robot import SerialRobot

def main():
    rng=np.random.default_rng(51);graph_checks=0
    for _ in range(24):
        q=rng.normal(size=(4,4,7))*SCALE
        mask=rng.random(q.shape[:2])>.4
        choices=[np.flatnonzero(m) for m in mask.T]
        ratios=[float(np.max(abs(np.diff(q[list(rows),np.arange(4)],axis=0))/SCALE)) for rows in product(*choices)]
        _,observed,_=search(q,mask)
        if ratios:assert abs(observed-min(ratios))<1e-12
        else:assert observed is None
        graph_checks+=1
    robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');tested=0;maxerr=0.
    # Non-singular saved configurations test recovering the original geometric branch,
    # including elbow and wrist choices, modulo equivalent full turns.
    for t in ['R11_W009','R21_W044','R11_W030']:
        _,qs,valid,_,_=inputs(t);seeds=qs[valid]
        for q in seeds[np.linspace(0,len(seeds)-1,25,dtype=int)]:
            q=q.astype(float);frames=robot.transforms(q)[0]
            if abs(np.sin(q[5]))<1e-4:continue
            candidates=solutions(frames['link_6'],[q[0]],robot.limits)
            assert len(candidates)
            delta=candidates[:,1:]-q[1:]
            err=np.abs(np.arctan2(np.sin(delta),np.cos(delta))).max(1).min()
            assert err<1e-5,(t,err)
            maxerr=max(maxerr,float(err));tested+=1
    write(NEW/'controls.json',dict(status='PASSED',brute_force_graphs=graph_checks,rail_branch_round_trips=tested,max_branch_error_rad=maxerr,source_sha256=sha(__file__)))
    print(graph_checks,tested,maxerr)
if __name__=='__main__':main()
