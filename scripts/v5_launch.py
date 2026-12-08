"""Detach one explicit local research command, retaining PID, log and arguments."""
import argparse,os,subprocess,json,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('name');p.add_argument('command',nargs=argparse.REMAINDER);a=p.parse_args()
root=Path(__file__).resolve().parents[1];out=root/'results/v5';state=out/(a.name+'_process.json')
if state.exists():
    old=json.loads(state.read_text());proc=Path('/proc')/str(old['pid'])/'cmdline'
    if proc.exists():
        command=proc.read_text().split('\0');expected=old['command'][1:]
        alive=command[:-1][-len(expected):]==expected if expected else False
        if alive:raise RuntimeError('Job already running with the recorded command')
with (out/'logs'/(a.name+'.log')).open('a') as f:
    child=subprocess.Popen(a.command,cwd=root,env=os.environ.copy(),stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,close_fds=True)
state.write_text(json.dumps(dict(pid=child.pid,command=a.command,started_unix=time.time()),indent=2));print(child.pid,flush=True)
