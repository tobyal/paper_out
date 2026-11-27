"""Executable, resumable V2 nominal workflow. Calibration is a scope label.

Independent phase outputs remain reusable; a failed planner run cannot be
promoted to an accepted simulator trajectory by a zero process exit code.
"""
import os,sys,subprocess
from pathlib import Path
from .io import read_json,write_json,sha256
from .nominal import prepare_task


def run_nominal_pipeline(a):
    task=a.window or 'R12_W009';scene=a.scene or 'kinematics_debug'
    out=Path(a.output_root)/'industrial_nominal'/task
    if a.tool_length_m:out=out/f'tool_offset_{a.tool_length_m:g}'
    out=out/Path(a.checkpoint_root).name/f'seed{a.seed}'
    out.mkdir(parents=True,exist_ok=True)
    identity=dict(task=task,scene=scene,seed=a.seed,budget=a.budget,rail_mode=a.mode,lm_damping=a.lm_damping,tool_length_m=a.tool_length_m,urdf_sha256=sha256(a.urdf),
        weights_sha256=sha256(Path(a.checkpoint_root)/'best_weights.pkl'),station_sha256=sha256(a.station_config))
    if (out/'identity.json').exists():
        previous=read_json(out/'identity.json');previous.setdefault('tool_length_m',0.)
        if previous!=identity:raise ValueError('Pipeline resume identity mismatch; choose a new --output-root')
    write_json(out/'identity.json',identity)
    env=dict(os.environ,CUDA_VISIBLE_DEVICES=a.gpu,OMP_NUM_THREADS='4',MKL_NUM_THREADS='4')
    env['PYTHONPATH']=str(Path('src').resolve())+(os.pathsep+env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
    stages=a.stage if a.stage is not None else list(range(a.from_stage,8));records=[]
    def run(stage,label,cmd,artifact=None,isaac=False):
        if artifact and Path(artifact).exists():
            if not a.resume:raise FileExistsError(f'{artifact}: use --resume or new output root')
            return {'phase':stage,'action':label,'status':'REUSED','artifact':str(artifact)}
        child_env=dict(env)
        if isaac:child_env['CUDA_VISIBLE_DEVICES']='0'
        with (out/f'phase{stage}_{label}.log').open('w') as log:
            done=subprocess.run(cmd,env=child_env,stdout=log,stderr=subprocess.STDOUT)
        record={'phase':stage,'action':label,'status':'EXECUTED' if done.returncode==0 else 'FAILED','exit_code':done.returncode}
        if artifact and Path(artifact).exists():
            value=read_json(artifact);record.update(artifact=str(artifact),result_status=value.get('status'),success=value.get('success'))
        return record
    target=out/'target'/'target.npz';plan=out/'CppFlow'
    for stage in stages:
        if stage==0:
            record={'phase':0,'status':'REUSED','action':'pinned environment and upstream benchmark evidence',
                'evidence':'results/environment/provenance.json; results/E0; official worktrees unchanged'}
        elif stage==1:
            record=run(1,'preprocess',[sys.executable,'-m','industrial_cppflow.cli','prepare_paths',
                '--data-root',a.data_root,'--analysis-root',a.analysis_root,'--output-root',a.processed_root,'--resume'],Path(a.processed_root)/'manifest.json')
        elif stage==2:
            if not (a.resume and target.exists()):prepare_task(a.processed_root,task,a.station_config,out/'target',a.tool_length_m)
            record={'phase':2,'status':'PREPARED','scope':'industrial_nominal','artifact':str(out/'target'/'provenance.json')}
        elif stage in (3,5):
            methods=['B0_fixed','B1_numeric'] if stage==3 else ['CppFlow'];sub=[]
            for method in methods:
                folder=out/method
                cmd=[sys.executable,'scripts/plan_cppflow.py','--urdf',a.urdf,'--robot-config','configs/assumption/abb_reconstructed.json',
                    '--checkpoint-root',a.checkpoint_root,'--target-npz',str(target),'--scope','industrial_nominal','--scene',scene,
                    '--method',method,'--seed',str(a.seed),'--budget',str(a.budget),'--output-root',str(folder),
                    '--lm-damping',str(a.lm_damping),'--rail-mode',a.mode if stage==5 else 'free_7dof']
                sub.append(run(stage,method,cmd,folder/'metrics.json'))
            record={'phase':stage,'executions':sub}
        elif stage==4:
            record=run(4,'flow_diagnostics',[sys.executable,'scripts/diagnose_flow.py','--urdf',a.urdf,
                '--checkpoint-root',a.checkpoint_root,'--output-root',str(out/'flow_diagnostics')],out/'flow_diagnostics'/'diagnostics.json')
            record['acceptance']='Diagnostic execution is not convergence acceptance; training uses separate checkpointed train_ikflow CLI'
        elif stage==6:
            if not (plan/'metrics.json').exists() or not read_json(plan/'metrics.json').get('success'):
                record={'phase':6,'status':'NOT_RUN','reason':'No accepted CppFlow path for this exact task/configuration'}
            else:
                prep=run(6,'densify',[sys.executable,'scripts/prepare_dense_replay.py','--urdf',a.urdf,
                    '--path',str(plan/'path.npz'),'--output-root',str(out/'replay')],out/'replay'/'dense_validation.json')
                command=[a.isaac_python,'scripts/isaac_validate_robot.py','--urdf',a.urdf,
                    '--reference',str(out/'replay'/'reference.npz'),'--output-root',str(out/'replay'/'isaac'),'--batch-exit']
                if Path('assets/station_debug/station_visual.usda').exists():
                    command+=['--station-usd','assets/station_debug/station_visual.usda','--capture-stride','10']
                record=run(6,'isaac_replay',command,out/'replay'/'isaac'/'validation.json',isaac=True)
                record['densification']=prep
        else:
            # A resumed single-task pipeline must not overwrite the global
            # multi-experiment publication table with its one-task subset.
            record=run(7,'aggregate',[sys.executable,'scripts/aggregate_nominal.py','--root',str(out),'--output-root',str(out/'aggregate')])
        records.append(record);print(record,flush=True)
        write_json(out/'progress.json',{'scope':'Industrial Nominal Simulation','stages':records,
            'verified_industrial_complete':False,'collision_validation_required_separately':True})
