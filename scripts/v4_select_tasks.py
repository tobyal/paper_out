"""Choose cross-station cases by path length, without reading solver outcomes."""
from pathlib import Path
import numpy as np
from industrial_cppflow.io import write_json,sha256

root=Path('results/industrial_nominal/targets/tool_offset_0.59');records=[]
for robot in ['R11','R21','R22']:
    rows=[]
    for file in sorted(root.glob(robot+'_W*/target.npz')):
        with np.load(file) as data:n=len(data['target'])
        rows.append(dict(task_id=file.parent.name,waypoints=n,target_sha256=sha256(file)))
    rows.sort(key=lambda row:(row['waypoints'],row['task_id']))
    for label,index in [('shortest',0),('median',len(rows)//2),('longest',len(rows)-1)]:
        records.append(dict(rows[index],selection=label,robot=robot))
out=Path('results/v4/cross_station_selection.json')
if out.exists():raise FileExistsError(out)
write_json(out,dict(rule='Minimum, middle and maximum sampled path length in each other station; ties by task id; no planner outcomes inspected',
                   tasks=records,source_sha256=sha256(__file__)))
print(records,flush=True)
