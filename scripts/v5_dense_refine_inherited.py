"""Refine a failed dense TCP replay against the unchanged interpolated process target."""
import argparse,time
import numpy as np
import torch
from jrl.config import DEVICE
from cppflow.data_types import Problem,Constraints
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.learning import refine_pose
from industrial_cppflow.upstream_adapter import industrial_semantics
from industrial_cppflow.tcp_optimization import tcp_frame
from industrial_cppflow.clearance_scene import ClearanceScene
from industrial_cppflow.geometry import tool_poses
from industrial_cppflow.evaluation import evaluate_path
from v5_common import *
p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--tasks',nargs='+',required=True);p.add_argument('--source-root',default='results/v5');a=p.parse_args()
assert Path(a.name).name==a.name;out=OUT/'supplements'/a.name;out.mkdir(parents=True,exist_ok=True);source_root=ROOT/a.source_root
source_method='flow' if source_root==OUT else read(source_root/'config.json')['method']
assert source_method in ['flow','numeric']
cfg=dict(tasks=sorted(a.tasks),method='existing_'+source_method+'_path_dense_TCP_refinement',candidate_source=source_method,refine_steps=80,refinement_budget_s=50,source_root=a.source_root,
    source_sha256=sha(ROOT/'scripts/v5_supplement.py'),planner_sha256=sha(__file__),scope='Additional pose LM on interpolated original TCP targets; no new sampling or training; separate 50 s budget after geometry initialization')
if (out/'config.json').exists():assert read(out/'config.json')==cfg
else:write(out/'config.json',cfg)
robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf');scene=None;base=None;selected={}
for task in cfg['tasks']:
    folder=out/'refinement'/task;folder.mkdir(parents=True,exist_ok=True);source=source_root/'validation'/task/'dense/reference.npz';ref=load(source)
    original=next(r for r in population() if r['task']==task);parameters=load(ROOT/original['target'])
    assert np.array_equal(parameters['T_F_TCP'],ref['T_F_TCP']) and np.array_equal(parameters['T_C_B0'],ref['T_C_B0'])
    if (folder/'metrics.json').exists():
        m=read(folder/'metrics.json');assert m['source_reference_sha256']==sha(source) and m['script_sha256']==sha(__file__) and sha(folder/'path.npz')==m['path_sha256']
    else:
        if base is None or not np.array_equal(base,ref['T_C_B0']):
            base=ref['T_C_B0']
            if scene is None:
                scene=ClearanceScene(robot,base,.020);scene.state(np.mean(robot.actuated_joints_limits,axis=1));scene.distances(np.mean(robot.actuated_joints_limits,axis=1))
            else:
                inv=np.linalg.inv(base)
                for g in scene.geometries+scene.lod:g.setCurrentTransform(inv[:3,:3].T.ravel().tolist(),inv[:3,3].tolist())
        robot._actuated_joint_limits=list(robot.actuated_joints_limits);robot._actuated_joint_limits[0]=tuple(parameters['rail_limits_m']);limits=np.array(robot.actuated_joints_limits)
        tool=ref['T_F_TCP'];target=ref['target'];tcp_target=ref['nominal_tcp_target']
        assert np.max(np.abs(tool_poses(target,tool)[:,:3]-tcp_target[:,:3]))<1e-12
        problem=Problem(Constraints(.01,.1,7.,2.),torch.tensor(target,device=DEVICE,dtype=torch.float32),None,robot,task,'industrial_nominal',[],[],[],[])
        q=torch.tensor(ref['q'],device=DEVICE,dtype=torch.float32);torch.cuda.synchronize();started=time.perf_counter()
        with industrial_semantics('kinematics_debug',lm_damping=.001):
            with tcp_frame(robot,problem,tool):q=refine_pose(robot,q,problem.target_path,80)
        lim=torch.tensor(limits,device=DEVICE,dtype=q.dtype);q=q.clamp(lim[:,0]+1e-6,lim[:,1]-1e-6);torch.cuda.synchronize();Q=q.cpu().numpy()
        actual=robot.forward_kinematics_klampt(Q);m=evaluate_path(Q,tcp_target,tool_poses(actual,tool),limits,scene='kinematics_debug')
        interval=scene.verify_path(Q,deadline=started+50) if m['success'] else None;elapsed=time.perf_counter()-started
        success=bool(m['success'] and interval and interval['passed'] and elapsed<=50)
        np.savez_compressed(folder/'path.npz',q=Q,target=target,actual=actual,nominal_tcp_target=tcp_target,source_sample_mapping=ref['sample_mapping'],
            **{k:ref[k] for k in ['task_id','scope','T_C_B0','T_C_O','T_F_TCP'] if k in ref})
        m.update(success=success,interval=interval,incremental_seconds=elapsed,script_sha256=sha(__file__),source_reference_sha256=sha(source),
            original_target_sha256=original['target_sha256'],path_sha256=sha(folder/'path.npz'),refine_steps=80,
            stage='Dense original TCP target refinement; inherited '+source_method+' candidate/DP path; official pose LM; no new network generation')
        write(folder/'metrics.json',m);print('DENSE REFINEMENT',task,success,elapsed,m['pos_err_mm'],flush=True)
    path=str((folder/'path.npz').relative_to(ROOT));selected[task]=dict(task=task,path=path,sha256=sha(ROOT/path),surface_online_passed=m['success'],
        kind='dense_target_TCP_refinement',initial_seconds=0,reselection_new_seconds=m['incremental_seconds'],existing_audit=None)
    write(out/'selected.json',selected)
write(out/'select_completed.json',dict(status='COMPLETED',tasks=len(selected),planner_sha256=sha(__file__)))
