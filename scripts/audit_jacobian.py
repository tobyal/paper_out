import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.robot import jrl_robot,SerialRobot
from industrial_cppflow.io import write_json


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--output-root',required=True);a=p.parse_args()
    import torch
    from jrl.config import DEVICE
    r=jrl_robot(a.urdf);serial=SerialRobot(a.urdf);lim=serial.limits
    q=np.random.default_rng(20261127).uniform(lim[:,0]+.01,lim[:,1]-.01,(100,7))
    x=torch.tensor(q,device=DEVICE,dtype=torch.float32)
    ref=np.array([serial.jacobian(row)[[3,4,5,0,1,2]] for row in q])
    original=r.upstream_jacobian(x).cpu().numpy();fixed=r.jacobian(x).cpu().numpy()
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out/'jacobians.npz',q=q,reference=ref,upstream=original,adapted=fixed)
    report={'samples':100,'upstream_max_abs_error':float(abs(ref-original).max()),
        'adapter_max_abs_error':float(abs(ref-fixed).max()),
        'status':'PASSED' if abs(ref-fixed).max()<1e-5 else 'FAILED',
        'reason':'terminal fixed flange rotation corrupts last joint frame in upstream joint-FK Jacobian',
        'reference':'independent double precision geometric Jacobian; independently finite-difference tested'}
    write_json(out/'validation.json',report);print(report)

if __name__=='__main__':main()
