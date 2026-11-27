import collections,csv
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json
from jrl.robots import get_robot

rows=[];robots={};counts=collections.Counter()
for path in sorted(Path('results/E0/official').rglob('metrics.json')):
    m=read_json(path)
    if m.get('success'):continue
    for key,valid in m.get('conditions',{}).items():
        if not valid:counts[key]+=1
    overflow_m=None;overflow_deg=None
    if (path.parent/'paths.npz').exists():
        name=m['problem'].split('__')[0]
        if name not in robots:robots[name]=get_robot(name)
        r=robots[name];q=np.load(path.parent/'paths.npz')['q'];lim=np.array(r.actuated_joints_limits)
        overflow=np.maximum(np.maximum(lim[:,0]-q,q-lim[:,1]),0)
        overflow_m=float(overflow[:,r.prismatic_joint_idxs].max(initial=0));overflow_deg=float(np.rad2deg(overflow[:,r.revolute_joint_idxs]).max(initial=0))
    rows.append({'run':str(path.parent),'problem':m.get('problem'),'seed':m.get('seed'),'upstream_is_valid':m.get('upstream_is_valid'),
        'violated_conditions':','.join(k for k,v in m.get('conditions',{}).items() if not v),
        'max_limit_overshoot_m':overflow_m,'max_limit_overshoot_deg':overflow_deg,
        'environment_colliding_states':m.get('env_colliding_states')})
out=Path('results/aggregate');out.mkdir(exist_ok=True)
with (out/'upstream_failures.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
write_json(out/'upstream_failure_summary.json',{'failed_runs':len(rows),'violated_conditions':dict(counts),
    'note':'Exact limit checks retained. Tiny floating-point overshoots reported separately; thresholds were not silently relaxed.'})
print(dict(counts))
