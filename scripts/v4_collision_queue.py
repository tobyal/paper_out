"""Run the remaining numerical baseline, cross-station cases and independent FCL."""
import os,subprocess,sys,time
from pathlib import Path
from industrial_cppflow.io import read_json,write_json,sha256


def main():
    root=Path('results/v4');code=(root/'code_collision_20261129').resolve();logs=root/'logs'
    env=dict(os.environ,PYTHONPATH=str(code/'src'));state=dict(source_sha256=sha256(__file__),jobs=[])
    smoke=root/'numeric_mesh_smoke';prior=read_json(smoke/'manifest.json')
    assert prior['source_sha256']==sha256(code/'scripts/v4_collision_plan.py')
    assert prior['k']==175 and prior['refine_steps']==80 and prior['seed']==1
    for task in ['R12_W001','R12_W005']:
        hashes=read_json(smoke/task/'artifacts.json')
        assert all(sha256(smoke/task/name)==value for name,value in hashes.items())
    remaining=[p.parent.name for p in sorted(Path('results/industrial_nominal/targets/tool_offset_0.59').glob('R12_W*/target.npz'))
               if p.parent.name not in ['R12_W001','R12_W005']]
    assert len(remaining)==22
    selected=[r['task_id'] for r in read_json(root/'cross_station_selection.json')['tasks']]
    def run(name,python,script,args):
        command=[python,str(code/'scripts'/script),*args]
        record=dict(name=name,command=command,started_unix=time.time());state['jobs'].append(record)
        write_json(root/'collision_queue.json',state);print('START',name,flush=True)
        with (logs/(name+'.log')).open('a') as f:record['exit_code']=subprocess.run(command,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
        record['finished_unix']=time.time();write_json(root/'collision_queue.json',state)
        if record['exit_code']:raise RuntimeError(name)
        print('FINISHED',name,flush=True)
    numeric=['--candidate-source','numeric','--k','175','--refine-steps','80','--variants','mesh_on']
    flow=['--candidate-source','flow','--checkpoint-root','checkpoints/abb_v2_capacity12_100k_seed0','--k','64','--refine-steps','40']
    for name,robot,tasks,flags,seed in [
        ('numeric_r12_remaining','R12',remaining,numeric,1),
        ('cross_station_flow','ALL',selected,flow,1),
        ('cross_station_numeric','ALL',selected,numeric,1)]:
        run(name,sys.executable,'v4_collision_plan.py',[
            '--output-root',str(root/name),'--robot',robot,'--tasks',*tasks,'--seed',str(seed),'--resume',*flags])
    for robot in ['R12','R11','R21','R22']:
        paths=[]
        for folder in ['numeric_mesh_smoke','numeric_r12_remaining','cross_station_flow','cross_station_numeric']:
            paths+=sorted((root/folder).glob(robot+'_W*/mesh_*/path.npz'))
        assert len(paths)==(24 if robot=='R12' else 9)
        output=root/'independent_fcl'/robot
        if (output/'validation.json').exists():
            existing=read_json(output/'validation.json')
            assert existing['status']=='COMPLETED'
            assert sorted(r['reference_sha256'] for r in existing['results'])==sorted(sha256(p) for p in paths)
            continue
        run('fcl_'+robot,'envs/geometry/bin/python','validate_fcl.py',[
            '--urdf','assets/assumption_robot/robot.urdf','--references',*map(str,paths),'--output-root',str(output)])


if __name__=='__main__':main()
