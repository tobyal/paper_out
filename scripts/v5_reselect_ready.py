"""Consume completed independent audits without head-of-line blocking.

The cached-pool repair function and its budget/identity are reused unchanged.
"""
import time
import numpy as np
from v5_common import *
from v5_reselect import repair
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.clearance_scene import ClearanceScene
selected=read(OUT/'selected.json') if (OUT/'selected.json').exists() else {};robot=None;scenes={}
while len(selected)<162:
    index=read(OUT/'audit_initial/index.json');ready=[r for r in population() if r['task'] not in selected and r['task'] in index]
    pending=[]
    for original in ready:
        row=initial(original);task=row['task'];folder=ROOT/index[task]['directory'];audit=read(folder/'summary.json')
        if row.get('prior_final_accepted'):
            path=row['prior_final_path'];kind='reused_v42_reselection' if row['prior_replanned'] else 'direct'
            if row['prior_replanned']:folder=ROOT/'results/v42/audit_repairs'/('flow_'+task)
        elif row['initial_success'] and clear(audit):path=row['initial_path'];kind='direct'
        else:pending.append(row);continue
        selected[task]=dict(task=task,path=path,sha256=sha(ROOT/path),kind=kind,surface_online_passed=True,initial_success=row['initial_success'],
            initial_seconds=row['initial_seconds'],reselection_new_seconds=0,accepted_stage=None,existing_audit=str(folder.relative_to(ROOT)))
        write(OUT/'selected.json',selected)
    for row in pending:
        task=row['task'];data=load(ROOT/row['target']);key=data['T_C_B0'].tobytes()
        if robot is None:robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
        if key not in scenes:
            scene=ClearanceScene(robot,data['T_C_B0'],.020);scene.state(np.mean(robot.actuated_joints_limits,axis=1));scene.distances(np.mean(robot.actuated_joints_limits,axis=1));scenes[key]=scene
        m=repair(row,robot,scenes[key],OUT/'reselection'/task);path='results/v5/reselection/'+task+'/path.npz';stage=m['accepted_stage']
        kind='DP_reselection' if stage=='DP' else 'extra_optimization' if m['success'] else 'failed_reselection'
        selected[task]=dict(task=task,path=path,sha256=sha(ROOT/path),kind=kind,surface_online_passed=m['success'],initial_success=row['initial_success'],
            initial_seconds=row['initial_seconds'],reselection_new_seconds=m['incremental_seconds'],accepted_stage=stage,existing_audit=None)
        write(OUT/'selected.json',selected)
    if not ready:time.sleep(3)
write(OUT/'reselection_completed.json',dict(status='COMPLETED',tasks=len(selected),dispatcher_sha256=sha(__file__)))
