"""Round-trip the wrist singularity, verify input provenance and frozen aggregates."""
import subprocess,warnings
import numpy as np
from scipy.spatial.transform import Rotation
from v52_rescue import singular_candidates
from v5_common import ROOT,sha,write
from industrial_cppflow.robot import SerialRobot
def main():
    robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    with warnings.catch_warnings():
        warnings.simplefilter('ignore',UserWarning)
        tests=[];worst=0
        for q in [np.array([.1,.3,.2,-.2,.7,0.,-.1]), np.array([-.8,-.4,.3,.15,-1.1,0.,.4]),np.array([1.,-.5,.55,-.2,.2,0.,1.2])]:
            f=robot.transforms(q)[0]['link_6'];tilt,c=singular_candidates(f,q[0],robot.limits)
            assert c and tilt<1e-4
            for s in c:
                F=robot.transforms(s)[0]['link_6']
                err=np.max(np.abs(f-F));worst=max(err,worst)
                assert err<1e-8 and ((s>=robot.limits[:,0]-1e-12)&(s<=robot.limits[:,1]+1e-12)).all()
            tests.append(len(c))
        q[5]=.64;f=robot.transforms(q)[0]['link_6'];tilt,c=singular_candidates(f,q[0],robot.limits);assert tilt>.11 and not c
    base='9f427860e13995a3bbec173a8a02e2cb70f85682'
    frozen=['results/aggregate/v5','results/aggregate/v51','docs/V5_research_report.md','docs/V51_failure_report.md']
    subprocess.run(['git','diff','--exit-code',base,'--',*frozen],cwd=ROOT,check=True)
    write(ROOT/'results/v52/controls.json',dict(status='PASSED',singular_split_counts=tests,worst_homogeneous_matrix_error=worst,nonsingular_rejection_deg=tilt,baseline_commit=base,frozen_paths=frozen,script_sha256=sha(__file__)))
if __name__=='__main__':main()
