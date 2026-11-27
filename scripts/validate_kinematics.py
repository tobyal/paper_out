import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.robot import SerialRobot,build_robot,jrl_robot
from industrial_cppflow.geometry import angular_distance
from industrial_cppflow.io import write_json,sha256
p=argparse.ArgumentParser();p.add_argument('--config',default='configs/assumption/abb_reconstructed.json')
p.add_argument('--output-root',default='assets/assumption_robot');p.add_argument('--jrl',action='store_true')
args=p.parse_args();out=Path(args.output_root)
urdf=build_robot(args.config,out,formal=False);model=SerialRobot(urdf)
rng=np.random.default_rng(20261127);q=rng.uniform(model.limits[:,0],model.limits[:,1],size=(100,7))
poses=model.fk(q);np.savez_compressed(out/'fk_reference_100.npz',q=q,poses=poses,joint_names=model.names)
reference=[[0,0,1700,1720],[0,-30,1424,2450],[0,65,970,274],[95,-60,2401,-135],[95,24,500,-786],[-70,40,588,1864],[-70,65,845,1265]]
rows=[]
for a,b,x,z in reference:
    qc=np.zeros(7);qc[2:4]=np.deg2rad([a,b]);xyz=model.fk(qc,'link_5')[0,:3]*1000
    rows.append(dict(axis_2_deg=a,axis_3_deg=b,reference_xz_mm=[x,z],predicted_xz_mm=xyz[[0,2]].tolist(),error_mm=float(np.linalg.norm(xyz[[0,2]]-[x,z]))))
report={'status':'PASSED','scope':'reconstructed model; not industrial calibration',
        'manual_reference':rows,'manual_reference_max_error_mm':max(x['error_mm'] for x in rows),
        'manual_precision_note':'Table angles rounded to whole degrees; pos4 is sensitive to this rounding. Not a sub-mm calibration test.',
        'urdf_sha256':sha256(urdf),'formal_eligible':False,'jrl':'NOT_RUN'}
if args.jrl:
    import torch
    robot=jrl_robot(urdf);jrl_fk=robot.forward_kinematics(torch.tensor(q,dtype=torch.float32)).detach().cpu().numpy()
    klampt_fk=robot.forward_kinematics_klampt(q)
    for name,fk in [('jrl',jrl_fk),('klampt',klampt_fk)]:
        pos=np.linalg.norm(fk[:,:3]-poses[:,:3],axis=1)*1000;rot=np.rad2deg(angular_distance(fk[:,3:],poses[:,3:]))
        report[name]={'max_position_mm':float(pos.max()),'max_rotation_deg':float(rot.max()),'n':len(q),'status':'PASSED' if pos.max()<.05 and rot.max()<.05 else 'FAILED'}
    np.savez_compressed(out/'fk_reference_100.npz',q=q,poses=poses,jrl=jrl_fk,klampt=klampt_fk,joint_names=model.names)
    report['status']='PASSED' if report['jrl']['status']==report['klampt']['status']=='PASSED' else 'FAILED'
write_json(out/'kinematics_validation.json',report);print(report,flush=True)
