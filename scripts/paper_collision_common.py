"""Shared read-only geometry and frozen-pose selection for paper collision audit."""
from pathlib import Path
import hashlib,json,sys,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'src'))
from industrial_cppflow.robot import SerialRobot
NAMES=['robot_base']+[f'link_{i}' for i in range(1,7)]
VEHICLE={'frame':'车架数模下降70.obj','lower':'底盘下降70.obj','doors':'车门数模下降70.obj'}
PUBLIC=ROOT/'results/paper_collision_audit';PRIVATE=ROOT/'results/paper_collision_audit_private'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def write(path,data):Path(path).parent.mkdir(parents=True,exist_ok=True);Path(path).write_text(json.dumps(data,ensure_ascii=False,indent=2))
def load(p):
    with np.load(p) as d:return {k:d[k] for k in d.files}
def selection():
    manifest=ROOT/'results/paper_final_v2_private/reused_nodes/render_manifest.json'
    d=json.loads(manifest.read_text());frames=[f for f in d['frames'] if f['kind']!='kinematics'];assert len(frames)==10
    paths={}
    for f in frames:
        p=ROOT/f['source_npz'];assert sha(p)==f['source_npz_sha256'];data=load(p)
        assert hashlib.sha256(data['q'][f['sample_index']].tobytes()).hexdigest()==f['q_sha256']
        key=f['key'] if f['kind']=='mechanism' else f['key'].rsplit('_',1)[0]+'_dense_on'
        if key not in paths:paths[key]=dict(key=key,path=p,data=data,frames=[])
        paths[key]['frames'].append(f)
    assert len(paths)==6
    return list(paths.values()),frames
def robot_meshes():
    import trimesh
    tree=ET.parse(ROOT/'assets/assumption_robot/robot.urdf').getroot();out={}
    for link in tree.findall('link'):
        col=link.find('collision');vis=link.find('visual')
        if col is None:continue
        tag=col.find('geometry/mesh');path=Path(tag.get('filename'));m=trimesh.load(path,process=False)
        scale=np.fromstring(tag.get('scale','1 1 1'),sep=' ');T=np.eye(4);o=col.find('origin')
        if o is not None:T[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ');T[:3,:3]=Rotation.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0'),sep=' ')).as_matrix()
        assert ET.tostring(col.find('geometry'))==ET.tostring(vis.find('geometry'))
        out[link.get('name')]=dict(vertices=np.asarray(m.vertices)*scale,faces=np.asarray(m.faces),origin=T,source=path,source_sha256=sha(path))
    adjacent={tuple(sorted((j.find('parent').get('link'),j.find('child').get('link')))) for j in tree.findall('joint')}
    return out,adjacent
def car_arrays(component):
    source=ROOT/'data/raw/涂装工站'/VEHICLE[component];cache=ROOT/'assets/nominal_vehicle_cache'/(sha(source)+'_metres.npz')
    with np.load(cache) as d:v=d['vertices'];f=d['indices']
    return v,f,dict(source=source.relative_to(ROOT).as_posix(),source_sha256=sha(source),cache=cache.relative_to(ROOT).as_posix(),cache_sha256=sha(cache))
def usd_arrays(prim,world=False):
    from pxr import UsdGeom
    m=UsdGeom.Mesh(prim);v=np.asarray(m.GetPointsAttr().Get(),float);counts=np.asarray(m.GetFaceVertexCountsAttr().Get());assert np.all(counts==3)
    f=np.asarray(m.GetFaceVertexIndicesAttr().Get(),np.int32).reshape(-1,3)
    if world:
        T=np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim)).T;v=v@T[:3,:3].T+T[:3,3]
    return v,f
def lod_arrays(component):
    from pxr import Usd
    path=ROOT/'assets/station_debug'/component/'visual.usdc';stage=Usd.Stage.Open(str(path));v,f=usd_arrays(stage.GetPrimAtPath('/Asset/Mesh'),True)
    return v,f,dict(source=path.relative_to(ROOT).as_posix(),source_sha256=sha(path))
