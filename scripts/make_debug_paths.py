"""FK-generated integration fixtures; NEVER industrial target replacements."""
import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.io import write_json,sha256
from industrial_cppflow.geometry import discretize

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--output-root',required=True);a=p.parse_args()
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True);r=SerialRobot(a.urdf)
    for i,n in enumerate([29,50,108]):
        t=np.linspace(0,1,n)
        center=np.array([[-.5,.2,-.3,.3,.2,.4,-.3],[.2,-.4,.1,-.2,.3,-.4,.2],[1.,.5,.3,-.4,-.2,.5,-.4]][i])
        delta=np.array([.1,.08,.04,-.03,.08,.04,.1])
        q=center+np.sin(t*np.pi*.5)[:,None]*delta
        target=r.fk(q)
        np.savez_compressed(out/f'fk_fixture_{i}.npz',target=target,external_axis_m=q[:,0],q_truth=q)
    write_json(out/'manifest.json',{'scope':'SYNTHETIC integration fixtures, generated from nominal model; not RAPID targets',
        'urdf_sha256':sha256(a.urdf),'count':3,'purpose':'exercise full flow/DP/LM/baselines/replay while calibration is blocked',
        'formal_eligible':False,'sampling':'known smooth joint paths, 29/50/108 points; not official 5mm/2deg industrial resampling'})

if __name__=='__main__':main()
