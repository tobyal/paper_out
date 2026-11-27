"""Complete available cohort collision audit; one persistent original mesh scene."""
import argparse,time
from pathlib import Path
import numpy as np
from industrial_cppflow.mesh_scene import MeshScene
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.io import write_json,sha256

p=argparse.ArgumentParser();p.add_argument('--planning-root',required=True);p.add_argument('--output-root',required=True)
a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
paths=sorted(Path(a.planning_root).glob('R12_W*/CppFlow/seed0/path.npz'))
if not paths:raise ValueError('No paths')
with np.load(paths[0]) as data:base=data['T_C_B0']
robot=jrl_robot('assets/assumption_robot/robot.urdf');scene=MeshScene(robot,base)
rows=[]
for path in paths:
    with np.load(path) as data:q=data['q'];assert np.array_equal(data['T_C_B0'],base)
    start=time.perf_counter();sc,ec=scene.path(q)
    row=dict(task_id=path.parents[2].name,samples=len(q),self_colliding_states=int(sc.sum()),
        environment_colliding_states=int(ec.sum()),seconds=time.perf_counter()-start,reference_sha256=sha256(path))
    np.savez_compressed(out/(path.parents[2].name+'.npz'),self_collision=sc,environment_collision=ec)
    rows.append(row);print(row,flush=True)
    write_json(out/'audit.json',dict(scope=scene.scope,source_meshes=scene.sources,load_seconds=scene.load_seconds,
        source_sha256=sha256(__file__),engine_sha256=sha256(Path(__file__).resolve().parents[1]/'src/industrial_cppflow/mesh_scene.py'),
        available_paths=len(paths),checked_paths=len(rows),rows=rows,unavailable_paths_are_not_successes=True))
