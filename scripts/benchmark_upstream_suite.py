import argparse,subprocess,sys,time
from pathlib import Path
from industrial_cppflow.io import write_json,read_json
p=argparse.ArgumentParser();p.add_argument('--seeds',type=int,default=10);p.add_argument('--budget',type=float,default=60)
p.add_argument('--resume',action='store_true');p.add_argument('--problems',nargs='+')
p.add_argument('--output-root',default='results/E0/official/main');args=p.parse_args()
problems=['panda__1cube','fetch__hello','fetch_arm__circle','fetch__circle','fetch__rot_yz','fetch__s','fetch__square',
          'fetch_arm__hello','fetch_arm__rot_yz','fetch_arm__s','fetch_arm__square','panda__2cubes','panda__flappy_bird']
problems=args.problems or problems
base=Path(args.output_root);jobs=[]
for seed in range(args.seeds):
    for problem in problems:jobs.append(dict(problem=problem,seed=seed,status='NOT_RUN'))
write_json(base/'planned_runs.json',{'jobs':jobs,'budget':args.budget,'predeclared_seeds':list(range(args.seeds)),
    'comparison':'official CppFlow only; formal ABB benchmark remains separate'})
for job in jobs:
    out=base/job['problem']/'CppFlow'/str(job['seed'])/'run001';out.mkdir(parents=True,exist_ok=True)
    if (out/'metrics.json').exists():
        if not args.resume:raise FileExistsError(out)
        cfg=read_json(out/'config.json') if (out/'config.json').exists() else {}
        if cfg.get('budget',args.budget)!=args.budget:raise ValueError('Changed budget requires a new output root')
        job['status']=read_json(out/'metrics.json')['status'];continue
    command=[sys.executable,'scripts/upstream_benchmark.py','--problem',job['problem'],'--seed',str(job['seed']),
             '--budget',str(args.budget),'--output-root',str(out)]
    write_json(out/'invocation.json',{'argv':command})
    t=time.perf_counter()
    with (out/'run.log').open('a' if args.resume else 'x') as log:
        try:
            result=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,timeout=args.budget+120)
            code=result.returncode
        except subprocess.TimeoutExpired:code=124
    if not (out/'metrics.json').exists():
        write_json(out/'metrics.json',dict(job,status='FAILED',success=False,method='official_CppFlow',
            failure_reason='optimization_timeout' if code==124 else 'dependency_or_runtime_failure',exit_code=code))
    metric=read_json(out/'metrics.json');job['status']=metric['status']
    print(job['problem'],job['seed'],job['status'],f'{time.perf_counter()-t:.2f}s',flush=True)
    write_json(base/'suite_progress.json',{'jobs':jobs,'finished':sum(x['status']!='NOT_RUN' for x in jobs),'planned':len(jobs)})
