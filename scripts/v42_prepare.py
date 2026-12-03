"""Export existing display geometry and conservative reach coefficients, unchanged."""
import itertools
import numpy as np
from v42_common import *
out=OUT/'geometry';out.mkdir(parents=True,exist_ok=True)
meshes,adjacent=robot_meshes();robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
pairs=[(x,y) for x,y in itertools.combinations(NAMES,2) if tuple(sorted((x,y))) not in adjacent]
bounds=MotionBounds(robot,meshes,pairs);sources={}
for c in VEHICLE:
    path=out/(c+'.npz');v,f,s=lod_arrays(c)
    if not path.exists():np.savez_compressed(path,vertices=v,indices=f)
    with np.load(path) as old:assert np.array_equal(v,old['vertices']) and np.array_equal(f,old['indices'])
    sources[c]=dict(**s,cache_sha256=sha(path))
write(out/'manifest.json',dict(lod=sources,urdf_sha256=sha(ROOT/'assets/assumption_robot/robot.urdf'),
    source_robot_hashes={n:d['source_sha256'] for n,d in meshes.items()},self_pairs=pairs,
    pair_coefficients=np.vstack([bounds.env,bounds.env,bounds.self_pairs]).tolist(),script_sha256=sha(__file__)))
print('PREPARED existing LOD without geometry changes',flush=True)
