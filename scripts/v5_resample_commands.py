"""Preserve the source path and targets; enforce steps after float32 quantization."""
import argparse,time
import numpy as np
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.geometry import tool_poses,slerp,angular_distance
from v5_common import *
p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--source-root',required=True);p.add_argument('--tasks',nargs='+',required=True);a=p.parse_args()
source=ROOT/a.source_root;out=OUT/'supplements'/a.name;out.mkdir(parents=True,exist_ok=True)
method=read(source/'config.json')['method'];assert method in ['flow','numeric']
cfg=dict(tasks=sorted(a.tasks),method='float32_safe_command_resampling',candidate_source=method,source_root=a.source_root,
    source_sha256=sha(ROOT/'scripts/v5_supplement.py'),planner_sha256=sha(__file__),scope='Command interpolation only; original selected q, targets, model and limits unchanged; no planning or neural training')
if (out/'config.json').exists():assert read(out/'config.json')==cfg
else:write(out/'config.json',cfg)
robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');selected={}
for task in cfg['tasks']:
    old=read(source/'selected.json')[task];data=load(ROOT/old['path']);q=data['q'].astype(np.float64);tool=data['T_F_TCP'];target=tool_poses(data['target'],tool)
    folder=out/'validation'/task/'dense';folder.mkdir(parents=True,exist_ok=True)
    if not(folder/'dense_validation.json').exists():
        started=time.perf_counter();commands=[q[0].astype(np.float32)];refs=[target[0]];mapping=[[0,0.]];increased=[]
        for i in range(len(q)-1):
            delta=np.abs(q[i+1]-q[i]);steps=max(1,int(np.ceil(delta[0]/.002)),int(np.ceil(delta[1:].max()/np.deg2rad(.5))));initial_steps=steps
            while True:
                alpha=np.arange(steps+1,dtype=np.float64)/steps
                segment=((1-alpha[:,None])*q[i]+alpha[:,None]*q[i+1]).astype(np.float32)
                change=np.abs(np.diff(segment.astype(np.float64),axis=0))
                if change[:,0].max()<=.002 and change[:,1:].max()<=np.deg2rad(.5):break
                steps+=1;assert steps<100000
            if steps!=initial_steps:increased.append(dict(segment=i,initial_subdivisions=initial_steps,final_subdivisions=steps))
            for j in range(1,steps+1):
                t=j/steps;commands.append(segment[j]);mapping.append([i,t]);refs.append(np.r_[target[i,:3]*(1-t)+target[i+1,:3]*t,slerp(target[i,3:],target[i+1,3:],t)])
        Q=np.array(commands);tcp=np.array(refs);actual=robot.fk(Q);tip=tool_poses(actual,tool);position=np.linalg.norm(tip[:,:3]-tcp[:,:3],axis=1)*1000;rotation=np.rad2deg(angular_distance(tip[:,3:],tcp[:,3:]))
        step=np.abs(np.diff(Q.astype(np.float64),axis=0));assert step[:,0].max()<=.002 and step[:,1:].max()<=np.deg2rad(.5)
        np.savez_compressed(folder/'reference.npz',q=Q,poses=actual,target=tool_poses(tcp,np.linalg.inv(tool)),nominal_tcp_target=tcp,joint_names=robot.names,sample_mapping=mapping,
            **{k:data[k] for k in ['task_id','scope','T_C_B0','T_C_O','T_F_TCP'] if k in data})
        d=dict(source_sha256=old['sha256'],urdf_sha256=sha(ROOT/'assets/assumption_robot/robot.urdf'),original_samples=len(q),dense_samples=len(Q),max_external_step_mm=2.,max_joint_step_deg=.5,
            measured_external_step_mm=float(step[:,0].max()*1000),measured_joint_step_deg=float(np.rad2deg(step[:,1:]).max()),
            position_max_mm=float(position.max()),rotation_max_deg=float(rotation.max()),pose_status='PASSED' if position.max()<=.1 and rotation.max()<=.1 else 'FAILED',collision_status='NOT_RUN',scope='industrial_nominal',industrial_success=False,
            interpolation_precision='float64',command_precision='float32',adaptive_subdivisions=increased,script_sha256=sha(__file__),resampling_seconds=time.perf_counter()-started)
        write(folder/'dense_validation.json',d)
    d=read(folder/'dense_validation.json');assert d['source_sha256']==old['sha256'] and d['script_sha256']==sha(__file__)
    v=read(source/'validation_index.json')[task]
    selected[task]=dict(old,kind='float32_safe_command_resampling',initial_seconds=0,reselection_new_seconds=0,command_resampling_seconds=d['resampling_seconds'],existing_audit=v['final_audit'])
    write(out/'selected.json',selected)
write(out/'select_completed.json',dict(status='COMPLETED',tasks=len(selected),source_sha256=sha(__file__)))
print('COMMAND RESAMPLING PREPARED',[(t,read(out/'validation'/t/'dense/dense_validation.json')['dense_samples']) for t in selected],flush=True)
