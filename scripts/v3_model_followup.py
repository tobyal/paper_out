"""Resume frozen V3 model comparisons, module ablations, and mesh confirmation."""
import os, subprocess, sys, time
from pathlib import Path
from industrial_cppflow.io import read_json, write_json, sha256


def main():
    root=Path('results/v3'); code=root/'code_fast'; logs=root/'logs'
    env=dict(os.environ,PYTHONPATH=str(code.resolve()/'src'))
    model_names={
        'v2_20k':'abb_v2_capacity12_100k_seed0',
        'fk_weak_bounds':'abb_v3_fk_consistency_10k_seed71',
        'fk_strong_bounds':'abb_v3_fk_bounds100_10k_seed71',
        'nll_reset10k':'abb_v3_nll_reset10k_seed71',
        'nll_extended100k':'abb_v3_capacity12_100k_steps100k_seed0',
    }
    ledger=root/'followup_queue.json'
    state={'source_sha256':sha256(__file__),'jobs':[]}
    def wait_for(path, predicate, timeout=7200):
        began=time.monotonic()
        while not(path.exists() and predicate(read_json(path))):
            if time.monotonic()-began>timeout:raise TimeoutError(str(path))
            time.sleep(10)
    def run(name, script, args):
        command=[sys.executable,str(code/'scripts'/script),*args]
        record={'name':name,'command':command,'started_unix':time.time()}
        state['jobs'].append(record);write_json(ledger,state)
        print('START',name,flush=True)
        with (logs/(name+'.log')).open('a') as stream:
            status=subprocess.run(command,env=env,stdout=stream,stderr=subprocess.STDOUT).returncode
        record.update(exit_code=status,finished_unix=time.time());write_json(ledger,state)
        if status:raise RuntimeError(f'{name}: exit {status}')
        print('FINISHED',name,flush=True)
    # The first three frozen confirmation evaluations were launched together.
    for name in list(model_names)[:3]:
        wait_for(root/'fresh_evaluation_fast'/name/'metrics.json',lambda x:x.get('status')=='PASSED')
    for name,checkpoint in model_names.items():
        checkpoint='checkpoints/'+checkpoint
        if name!='v2_20k':
            wait_for(Path(checkpoint)/'status.json',lambda x:x.get('status') in ('COMPLETED','PASSED'))
        if name.startswith('nll_'):
            run('fresh_fast_'+name,'evaluate_ikflow.py',[
                '--urdf','assets/assumption_robot/robot.urdf','--checkpoint-root',checkpoint,
                '--test-data',str(root/'fresh_fk_confirmation_20261129.npz'),
                '--clamp-inset','0.000001','--refinement-batch-size','4096',
                '--uniform-reference',str(root/'fresh_evaluation_fast/v2_20k'),
                '--output-root',str(root/'fresh_evaluation_fast'/name),'--resume'])
        run('fast_r12_model_'+name,'v3_batch.py',[
            '--code-root',str(code),'--checkpoint-root',checkpoint,
            '--output-root',str(root/('fast_r12_model_'+name)),
            '--seeds','1','--tcp-residual','--stable-pose','--resume'])
    run('fast_r12_ablation_corrected_seed2','v3_batch.py',[
        '--code-root',str(root/'code_fast_ablation'),'--checkpoint-root','checkpoints/'+model_names['v2_20k'],
        '--output-root',str(root/'fast_r12_ablation_corrected_seed2'),'--seeds','2',
        '--methods','A_flow','B_flow_DP','C_flow_LM','CppFlow',
        '--single-round','--tcp-residual','--stable-pose','--resume'])
    run('fast_r12_mesh_seed1','v3_collision_plan.py',[
        '--checkpoint-root','checkpoints/'+model_names['v2_20k'],
        '--output-root',str(root/'fast_r12_mesh_seed1'),'--seed','1','--resume'])


if __name__=='__main__':main()
