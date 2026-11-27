import argparse
import json
import sys
import subprocess
import os
from pathlib import Path
from .preprocessing import inspect_data, prepare_paths

SCRIPTS={
    'prepare_nominal_tasks':('prepare_nominal_tasks.py',[]),
    'diagnose_flow':('diagnose_flow.py',[]),'screen_nominal_reachability':('screen_nominal_reachability.py',[]),
    'aggregate_nominal':('aggregate_nominal.py',[]),
    'upstream_benchmark':('upstream_benchmark.py',[]),
    'validate_kinematics':('validate_kinematics.py',[]),
    'run_fixed_ik':('plan_cppflow.py',['--method','B0_fixed']),
    'generate_ikflow_dataset':('train_ikflow.py',['--dataset-only']),
    'train_ikflow':('train_ikflow.py',[]),'evaluate_ikflow':('evaluate_ikflow.py',[]),
    'plan_cppflow':('plan_cppflow.py',[]),
    'build_isaac_scene':('isaac_validate_robot.py',[]),'replay_and_validate':('isaac_validate_robot.py',[]),
    'convert_station_geometry':('convert_station_geometry.py',[]),
    'benchmark':('benchmark_debug.py',[]),'aggregate_results':('aggregate_results.py',[]),
    'run_pipeline':('run_pipeline.py',[]),'register_industrial_tasks':('register_industrial_tasks.py',[])}


def main(argv=None):
    argv=list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] in SCRIPTS:
        name,extra=SCRIPTS[argv[0]];root=Path(__file__).resolve().parents[2]
        executable=sys.executable
        if argv[0] in ('build_isaac_scene','replay_and_validate'):
            executable='/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh'
        elif argv[0]=='convert_station_geometry':executable=str(root/'envs/geometry/bin/python')
        env=dict(os.environ)
        env['PYTHONPATH']=str(root/'src')+(os.pathsep+env['PYTHONPATH'] if env.get('PYTHONPATH') else '')
        return subprocess.call([executable,str(root/'scripts'/name),*argv[1:],*extra],cwd=root,env=env)
    parser = argparse.ArgumentParser(description='Industrial CppFlow: reproducible, evidence-based stages')
    sub = parser.add_subparsers(dest='command', required=True)
    for name in SCRIPTS:sub.add_parser(name,help='Run '+SCRIPTS[name][0])
    b=sub.add_parser('build_robot');b.add_argument('--config',required=True);b.add_argument('--output-root',required=True)
    b.add_argument('--assumption-debug',action='store_true')
    for name in ('inspect_data','prepare_paths'):
        p = sub.add_parser(name)
        p.add_argument('--data-root',required=True)
        p.add_argument('--analysis-root',required=True)
        p.add_argument('--output-root',required=True)
        if name=='prepare_paths':
            p.add_argument('--resume',action='store_true')
    args = vars(parser.parse_args(argv))
    cmd = args.pop('command')
    if cmd=='build_robot':
        from .robot import build_robot
        print(build_robot(args['config'],args['output_root'],formal=not args['assumption_debug']));return 0
    report = {'inspect_data':inspect_data,'prepare_paths':prepare_paths}[cmd](**args)
    print(json.dumps({k:v for k,v in report.items() if k not in ('files','tasks','excluded')},ensure_ascii=False,indent=2))
    return 0 if report['status']=='PASSED' else 1


if __name__=='__main__':
    raise SystemExit(main())
