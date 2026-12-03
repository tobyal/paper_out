"""Independent source/LOD interval audit of repaired paths and dense replay inputs."""
import argparse,subprocess,json
from pathlib import Path
from v42_common import *
from v42_audit import AuditScene,audit

def main():
    p=argparse.ArgumentParser();p.add_argument('--repair-roots',nargs='+',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True);rows=[]
    for root in a.repair_roots:
        for metrics in sorted(Path(root).glob('*/metrics.json')):
            m=json.loads(metrics.read_text())
            if not m['success']:continue
            key=metrics.parent.name;path=metrics.parent/'path.npz';out=OUT/'validation'/key/'dense'
            if not (out/'dense_validation.json').exists():
                subprocess.run(['envs/planning/bin/python','scripts/prepare_dense_replay.py','--urdf','assets/assumption_robot/robot.urdf',
                    '--path',str(path),'--output-root',str(out)],check=True)
            dense=json.loads((out/'dense_validation.json').read_text());assert dense['source_sha256']==sha(path)
            for tag,source in [('',path),('_dense',out/'reference.npz')]:
                rows.append(dict(key=key+tag,path=str(source.resolve().relative_to(ROOT)),sha256=sha(source),old_success=None,kinematic_dense_status=dense['pose_status']))
    assert len({r['key'] for r in rows})==len(rows) and rows
    write(a.output/'selection.json',rows);scene=AuditScene();results=[]
    for row in rows:
        identity=dict(row,script_sha256=sha(__file__),audit_code_sha256=sha(ROOT/'scripts/v42_audit.py'))
        results.append(audit(scene,load(ROOT/row['path']),a.output/row['key'],identity))
        write(a.output/'partial.json',results)
    write(a.output/'audit.json',dict(status='COMPLETED',sources=scene.sources,paths=results))

if __name__=='__main__':main()
