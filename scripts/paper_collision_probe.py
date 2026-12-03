"""Read-only environment and mesh inventory for the targeted paper audit."""
from pathlib import Path
import hashlib,json,importlib.util,time,xml.etree.ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
print('PACKAGES',{x:bool(importlib.util.find_spec(x)) for x in ['fcl','klampt','trimesh','pxr','vtk','rtree','embreex','igl','scipy']},flush=True)
import trimesh
tree=ET.parse(ROOT/'assets/assumption_robot/robot.urdf').getroot()
for link in tree.findall('link'):
    tag=link.find('collision/geometry/mesh')
    if tag is None:continue
    p=Path(tag.get('filename'));m=trimesh.load(p,process=False);w=m.copy();w.merge_vertices()
    print('ROBOT',link.get('name'),len(m.vertices),len(m.faces),'welded',len(w.vertices),'closed',w.is_watertight,'consistent',w.is_winding_consistent,'volume',w.volume,flush=True)
for p in sorted((ROOT/'assets/nominal_vehicle_cache').glob('*.npz')):
    with np.load(p) as d:print('VEHICLE_CACHE',p.name,{k:(d[k].shape,str(d[k].dtype)) for k in d.files},flush=True)
from pxr import Usd,UsdGeom
stage=Usd.Stage.Open(str(ROOT/'results/v4/validation/R11_W002/isaac/scene.usda'))
for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
    if not prim.IsA(UsdGeom.Mesh):continue
    m=UsdGeom.Mesh(prim);print('USD_MESH',str(prim.GetPath()),'v',len(m.GetPointsAttr().Get()),'f',len(m.GetFaceVertexCountsAttr().Get()),'visibility',UsdGeom.Imageable(prim).ComputeVisibility(),'purpose',UsdGeom.Imageable(prim).ComputePurpose(),flush=True)
for path in ['results/v3/mesh_seed1_fcl_full/validation.json','results/v4/independent_fcl/R22/validation.json']:
    d=json.loads((ROOT/path).read_text());print('PREVIOUS_TIMING',path,'load',d['load_seconds'],'first_records',d['results'][:2],flush=True)
