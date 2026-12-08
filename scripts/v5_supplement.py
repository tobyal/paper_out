"""Separately budgeted larger-pool or numerical rescue, with unchanged targets."""
import argparse,subprocess,os,time,shutil
import numpy as np
from v5_common import *

def plan(a,out,cfg):
    if cfg['method']=='numeric' and cfg['seed']==1:
        from v42_common import cohort
        old={r['task']:r for r in cohort() if r['key'].startswith('numeric_')};reused={}
        for task in cfg['tasks']:
            if task not in old:continue
            source=ROOT/old[task]['pool'];configuration=read(source.parent.parent/'manifest.json')
            target=next(r for r in population() if r['task']==task)
            assert configuration['k']==175 and configuration['refine_steps']==80 and configuration['seed']==1 and configuration['targets'][task]==target['target_sha256']
            destination=out/'initial'/task
            if not destination.exists():shutil.copytree(source.parent,destination)
            reused[task]=dict(source=str(source.parent.relative_to(ROOT)),artifacts_sha256=sha(source.parent/'artifacts.json'))
        write(out/'numeric_historical_reuse.json',reused)
    code=OUT/'code_initial';command=['envs/planning/bin/python',str(code/'scripts/v4_collision_plan.py'),'--output-root',str(out/'initial'),
        '--robot','ALL','--tasks',*cfg['tasks'],'--candidate-source',cfg['method'],'--variants','mesh_on','--k',str(cfg['k']),
        '--refine-steps',str(cfg['refine_steps']),'--seed',str(cfg['seed']),'--budget','50','--resume']
    if cfg['method']=='flow':command+=['--checkpoint-root','checkpoints/abb_v2_capacity12_100k_seed0']
    with (out/'plan.log').open('a') as f:
        result=subprocess.run(command,cwd=ROOT,env=dict(os.environ,PYTHONPATH=str(code/'src')),stdout=f,stderr=subprocess.STDOUT)
    if result.returncode:raise RuntimeError('Supplement initial planner failed')

def row_for(task,out):
    row=dict(next(r for r in population() if r['task']==task));p=out/'initial'/task/'mesh_on/path.npz';pool=p.parent.parent/'candidates.npz';m=read(p.parent/'metrics.json')
    hashes=read(pool.parent/'artifacts.json')
    assert all(sha(pool.parent/name)==h for name,h in hashes.items())
    row.update(initial_path=str(p.relative_to(ROOT)),initial_sha256=sha(p),pool=str(pool.relative_to(ROOT)),pool_sha256=sha(pool),initial_success=m['success'],initial_seconds=m['measured_online_seconds'])
    return row

def audit_initial(a,out,cfg):
    from v42_audit import AuditScene,audit
    scene=None;index={}
    for task in cfg['tasks']:
        row=row_for(task,out);folder=out/'audit_initial'/task
        if (folder/'summary.json').exists():
            s=read(folder/'summary.json');assert s['identity']['sha256']==row['initial_sha256']
        else:
            if scene is None:scene=AuditScene()
            identity=dict(key=task,path=row['initial_path'],sha256=row['initial_sha256'],audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__))
            s=audit(scene,load(ROOT/row['initial_path']),folder,identity)
        index[task]=dict(directory=str(folder.relative_to(ROOT)),summary_sha256=sha(folder/'summary.json'));write(out/'audit_initial/index.json',index)

def select(a,out,cfg):
    from industrial_cppflow.robot import jrl_robot
    from industrial_cppflow.clearance_scene import ClearanceScene
    from v5_reselect import repair
    robot=None;scene=None;base=None;selected={}
    for task in cfg['tasks']:
        row=row_for(task,out);folder=out/'audit_initial'/task;s=read(folder/'summary.json')
        if row['initial_success'] and clear(s):
            path=row['initial_path'];okay=True;kind='supplement_initial_direct';seconds=0;existing=str(folder.relative_to(ROOT))
        else:
            if robot is None:robot=jrl_robot(ROOT/'assets/assumption_robot/robot.urdf')
            data=load(ROOT/row['target'])
            if base is None or not np.array_equal(base,data['T_C_B0']):
                base=data['T_C_B0']
                if scene is None:
                    scene=ClearanceScene(robot,base,.020);scene.state(np.mean(robot.actuated_joints_limits,axis=1));scene.distances(np.mean(robot.actuated_joints_limits,axis=1))
                else:
                    # Same meshes and BVHs; only the documented station-to-base transform changes.
                    transform=np.linalg.inv(base)
                    for geometry in scene.geometries+scene.lod:geometry.setCurrentTransform(transform[:3,:3].T.ravel().tolist(),transform[:3,3].tolist())
            dest=out/'reselection'/task;m=repair(row,robot,scene,dest);path=str((dest/'path.npz').relative_to(ROOT));okay=m['success'];seconds=m['incremental_seconds'];existing=None
            kind='supplement_DP' if m['accepted_stage']=='DP' else 'supplement_optimization' if okay else 'supplement_failed'
        selected[task]=dict(task=task,path=path,sha256=sha(ROOT/path),surface_online_passed=okay,kind=kind,
            initial_seconds=row['initial_seconds'],reselection_new_seconds=seconds,existing_audit=existing)
        write(out/'selected.json',selected)

def validate(a,out,cfg):
    from v42_audit import AuditScene,audit
    from v5_containment import ContainmentScene
    scene=None;containment=None;index=read(out/'validation_index.json') if (out/'validation_index.json').exists() else {};queue=[];representatives=set()
    def surface(folder,path,key):
        nonlocal scene
        digest=sha(path)
        if (folder/'summary.json').exists():
            s=read(folder/'summary.json');assert s['identity']['sha256']==digest and sha(folder/'queries.npz')==s['query_sha256'];return s
        if scene is None:scene=AuditScene()
        return audit(scene,load(path),folder,dict(key=key,path=str(path.relative_to(ROOT)),sha256=digest,audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'),wrapper_sha256=sha(__file__)))
    for task,row in read(out/'selected.json').items():
        if not row['surface_online_passed']:
            index[task]=dict(status='SUPPLEMENT_RESELECTION_FAILED');write(out/'validation_index.json',index);continue
        path=ROOT/row['path'];assert sha(path)==row['sha256'];data=load(path)
        folder=ROOT/row['existing_audit'] if row['existing_audit'] else out/'audit_final'/task
        s=surface(folder,path,task)
        if not clear(s):
            index[task]=dict(status='SUPPLEMENT_FINAL_FCL_FAILED');write(out/'validation_index.json',index);continue
        dense=out/'validation'/task/'dense'
        if not (dense/'dense_validation.json').exists():subprocess.run(['envs/planning/bin/python','scripts/prepare_dense_replay.py','--urdf','assets/assumption_robot/robot.urdf','--path',str(path),'--output-root',str(dense)],check=True)
        d=read(dense/'dense_validation.json');reference=dense/'reference.npz';ref=load(reference);assert d['source_sha256']==row['sha256']
        if np.array_equal(data['q'],ref['q']):dfolder=folder;ds=s
        else:dfolder=out/'audit_dense'/task;ds=surface(dfolder,reference,task+'_dense')
        if not clear(ds):
            index[task]=dict(status='SUPPLEMENT_DENSE_FCL_FAILED');write(out/'validation_index.json',index);continue
        if containment is None:containment=ContainmentScene()
        ct=containment.audit(folder,out/'containment_final'/task)
        cd=ct if dfolder==folder else containment.audit(dfolder,out/'containment_dense'/task)
        passed=ct['passed'] and cd['passed']
        index[task]=dict(status='DENSE_READY' if passed else 'SUPPLEMENT_CONTAINMENT_FAILED',dense_pose_status=d['pose_status'],reference_sha256=sha(reference),
            dense_reference=str(reference.relative_to(ROOT)),dense_states=len(ref['q']),final_audit=str(folder.relative_to(ROOT)),dense_audit=str(dfolder.relative_to(ROOT)),
            position_max_mm=d['position_max_mm'],rotation_max_deg=d['rotation_max_deg'])
        write(out/'validation_index.json',index)
        if passed:
            stride=5 if task[:3] not in representatives else 0
            if stride:representatives.add(task[:3])
            queue.append(dict(task=task,reference=str(reference.relative_to(ROOT)),reference_sha256=sha(reference),output=str((out/'validation'/task/'isaac').relative_to(ROOT)),capture_stride=stride))
        write(out/'simulation_queue.json',dict(complete=False,tasks=queue))
    write(out/'simulation_queue.json',dict(complete=True,tasks=queue));write(out/'validated.json',dict(status='COMPLETED',attempts=len(cfg['tasks']),geometry_accepted=len(queue)))

def main():
    p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--stage',choices=['prepare','plan','audit','select','validate'],required=True)
    p.add_argument('--tasks',nargs='*');p.add_argument('--method',choices=['flow','numeric'],default='flow');p.add_argument('--seed',type=int,default=1);a=p.parse_args()
    assert Path(a.name).name==a.name;out=OUT/'supplements'/a.name;out.mkdir(parents=True,exist_ok=True)
    if a.stage=='prepare':
        tasks=a.tasks if a.tasks else [k for k,r in read(OUT/'selected.json').items() if not r['surface_online_passed']]
        assert tasks and set(tasks)<={r['task'] for r in population()}
        cfg=dict(tasks=sorted(tasks),method=a.method,k=175,refine_steps=80,seed=a.seed,initial_budget_s=50,reselection_budget_s=50,
            source_sha256=sha(__file__),scope='Separately recorded supplemental solve; original targets/tool/geometry/acceptance unchanged')
        if (out/'config.json').exists():assert read(out/'config.json')==cfg
        else:write(out/'config.json',cfg)
    else:
        cfg=read(out/'config.json');assert cfg['source_sha256']==sha(__file__)
        started=time.time();{'plan':plan,'audit':audit_initial,'select':select,'validate':validate}[a.stage](a,out,cfg)
        write(out/(a.stage+'_completed.json'),dict(status='COMPLETED',started_unix=started,finished_unix=time.time(),source_sha256=sha(__file__)))
if __name__=='__main__':main()
