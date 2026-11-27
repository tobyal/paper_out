import argparse
from pathlib import Path
import numpy as np
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.geometry import slerp,angular_distance,tool_poses
from industrial_cppflow.io import write_json,sha256

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--path',required=True);p.add_argument('--output-root',required=True);a=p.parse_args()
    data=np.load(a.path);q=data['q'];tool=np.asarray(data.get('T_F_TCP',np.eye(4)))
    target=tool_poses(data['target'],tool);dense=[q[0]];refs=[target[0]];mapping=[[0,0.]]
    for i in range(len(q)-1):
        delta=abs(q[i+1]-q[i]);steps=max(1,int(np.ceil(delta[0]/.002)),int(np.ceil(delta[1:].max()/np.deg2rad(.5))))
        for j in range(1,steps+1):
            t=j/steps;dense.append(q[i]*(1-t)+q[i+1]*t)
            refs.append(np.r_[target[i,:3]*(1-t)+target[i+1,:3]*t,slerp(target[i,3:],target[i+1,3:],t)])
            mapping.append([i,t])
    dense=np.array(dense);tcp_refs=np.array(refs);refs=tool_poses(tcp_refs,np.linalg.inv(tool))
    robot=SerialRobot(a.urdf);actual=robot.fk(dense);tcp_actual=tool_poses(actual,tool)
    pos=np.linalg.norm(tcp_actual[:,:3]-tcp_refs[:,:3],axis=1)*1000;rot=np.rad2deg(angular_distance(tcp_actual[:,3:],tcp_refs[:,3:]))
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    extra={key:data[key] for key in ('task_id','scope','T_C_B0','T_C_O','T_F_TCP') if key in data}
    np.savez_compressed(out/'reference.npz',q=dense,poses=actual,target=refs,nominal_tcp_target=tcp_refs,joint_names=robot.names,sample_mapping=mapping,**extra)
    write_json(out/'dense_validation.json',{'source_sha256':sha256(a.path),'urdf_sha256':sha256(a.urdf),
        'original_samples':len(q),'dense_samples':len(dense),'max_external_step_mm':2.,'max_joint_step_deg':.5,
        'position_max_mm':float(pos.max()),'rotation_max_deg':float(rot.max()),
        'pose_status':'PASSED' if pos.max()<=.1 and rot.max()<=.1 else 'FAILED',
        'collision_status':'NOT_RUN','scope':str(data.get('scope','synthetic_debug')),
        'interpretation':'dense kinematic path check, not continuous safety proof','industrial_success':False})

if __name__=='__main__':main()
