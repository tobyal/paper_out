"""Exact-target link-6/vehicle conflict, independent of any IK solution.

The last link is rigidly attached to the flange, so its zero-error geometry is
fixed by the requested flange pose. This is not a proof over the tolerance ball.
"""
import argparse,time,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh,fcl
from scipy.spatial.transform import Rotation
from industrial_cppflow.geometry import pose_matrix
from industrial_cppflow.io import sha256,write_json
from validate_fcl import bvh

p=argparse.ArgumentParser();p.add_argument('--output-root',required=True);a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
urdf=Path('assets/assumption_robot/robot.urdf');root=ET.parse(urdf).getroot()
joint=next(j for j in root.findall('joint') if j.find('child').get('link')=='flange')
assert joint.get('type')=='fixed' and joint.find('parent').get('link')=='link_6'
origin=joint.find('origin');fixed=np.eye(4);fixed[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
fixed[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
link=next(l for l in root.findall('link') if l.get('name')=='link_6');mesh=trimesh.load(link.find('collision/geometry/mesh').get('filename'),process=False)
terminal=fcl.CollisionObject(bvh(mesh.vertices,mesh.faces));source=Path('data/raw/涂装工站/底盘下降70.obj');source_hash=sha256(source)
paths=sorted(Path('results/industrial_nominal/targets/tool_offset_0.59').glob('R12_W*/target.npz'))
with np.load(paths[0]) as data:base=data['T_C_B0']
world=np.linalg.inv(base);started=time.perf_counter()
with np.load(Path('assets/nominal_vehicle_cache')/(source_hash+'_metres.npz')) as data:body=bvh(data['vertices'],data['indices'])
body=fcl.CollisionObject(body,fcl.Transform(world[:3,:3],world[:3,3]));rows=[];request=fcl.CollisionRequest()
for path in paths:
    with np.load(path) as data:target=data['target'];assert np.array_equal(data['T_C_B0'],base)
    mask=[]
    for pose in target:
        T=pose_matrix(pose)@np.linalg.inv(fixed);terminal.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
        mask.append(bool(fcl.collide(terminal,body,request,fcl.CollisionResult())))
    row=dict(task_id=path.parent.name,samples=len(target),exact_target_terminal_colliding_states=sum(mask),target_sha256=sha256(path))
    rows.append(row);print(row,flush=True)
write_json(out/'diagnosis.json',dict(rows=rows,urdf_sha256=sha256(urdf),body_sha256=source_hash,source_sha256=sha256(__file__),
    seconds=time.perf_counter()-started,scope='nominal 0.59 m tool; exact target link6 vs chassis triangles; no IK or learned model involved',
    limitation='Does not prove infeasibility of every pose inside the acceptance tolerance ball; does not validate the nominal tool mounting.'))
