"""Transform original RAPID windows under one explicit station-wide scenario."""
import argparse
from industrial_cppflow.io import read_json,write_json
from industrial_cppflow.nominal import prepare_task
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--processed-root',default='data/processed')
    p.add_argument('--station-config',default='configs/assumption/station_nominal_v2.json')
    p.add_argument('--output-root',default='results/industrial_nominal/targets/flange_proxy')
    p.add_argument('--task',nargs='+');p.add_argument('--tool-length-m',type=float,default=0.)
    a=p.parse_args();tasks=read_json(Path(a.processed_root)/'manifest.json')['tasks'];records=[]
    for task in tasks:
        if a.task and task['task_id'] not in a.task:continue
        target=prepare_task(a.processed_root,task['task_id'],a.station_config,Path(a.output_root)/task['task_id'],a.tool_length_m)
        records.append({'task_id':task['task_id'],'target':str(target),'status':'PREPARED','planning_status':'NOT_RUN'})
    write_json(Path(a.output_root)/'ledger.json',{'scope':'industrial_nominal','tasks':records,'verified_industrial_eligible':False})
    print('Prepared',len(records),'original industrial windows')

if __name__=='__main__':main()
