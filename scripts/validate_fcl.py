"""Independent FCL triangles + NumPy/SciPy URDF FK; no JRL/Klampt query calls."""
import argparse,itertools,time,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh,fcl
from scipy.spatial.transform import Rotation
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.io import sha256,write_json


def bvh(vertices,indices):
    model=fcl.BVHModel();model.beginModel(len(vertices),len(indices))
    model.addSubModel(np.asarray(vertices,dtype=np.float64),np.asarray(indices,dtype=np.int32));model.endModel()
    return model


def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--references',nargs='+',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--data-root',default='data/raw/涂装工站')
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    if (out/'validation.json').exists():raise FileExistsError(out)
    start=time.perf_counter();robot=SerialRobot(a.urdf);tree=ET.parse(a.urdf).getroot();objects={};origins={}
    adjacent={tuple(sorted((j.find('parent').get('link'),j.find('child').get('link')))) for j in tree.findall('joint')}
    for link in tree.findall('link'):
        collision=link.find('collision')
        if collision is None:continue
        mesh=collision.find('geometry/mesh');name=link.get('name');geometry=trimesh.load(mesh.get('filename'),process=False)
        scale=np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
        objects[name]=fcl.CollisionObject(bvh(geometry.vertices*scale,geometry.faces));origin=np.eye(4);tag=collision.find('origin')
        if tag is not None:
            origin[:3,3]=np.fromstring(tag.get('xyz','0 0 0'),sep=' ')
            origin[:3,:3]=Rotation.from_euler('xyz',np.fromstring(tag.get('rpy','0 0 0'),sep=' ')).as_matrix()
        origins[name]=origin
    with np.load(a.references[0]) as data:base=data['T_C_B0']
    world=np.linalg.inv(base);vehicle=[];sources=[]
    for name in ['车架数模下降70.obj','底盘下降70.obj','车门数模下降70.obj']:
        source=Path(a.data_root)/name;source_hash=sha256(source);cache=Path('assets/nominal_vehicle_cache')/(source_hash+'_metres.npz')
        with np.load(cache) as data:model=bvh(data['vertices'],data['indices'])
        vehicle.append(fcl.CollisionObject(model,fcl.Transform(world[:3,:3],world[:3,3])))
        sources.append(dict(name=name,sha256=source_hash));print('FCL_LOADED',name,time.perf_counter()-start,flush=True)
    pairs=[(x,y) for x,y in itertools.combinations(objects,2) if tuple(sorted((x,y))) not in adjacent]
    load_seconds=time.perf_counter()-start;records=[]
    request=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
    def collide(x,y):return bool(fcl.collide(x,y,request,fcl.CollisionResult()))
    for file in a.references:
        with np.load(file) as data:q=data['q'];assert np.array_equal(base,data['T_C_B0'])
        rows=[];began=time.perf_counter()
        for i,row in enumerate(q):
            frames=robot.transforms(row)[0]
            for name,obj in objects.items():
                T=frames[name]@origins[name];obj.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
            sc=[(x,y) for x,y in pairs if collide(objects[x],objects[y])]
            ec=[(name,source['name']) for name,obj in objects.items() for source,geom in zip(sources,vehicle) if collide(obj,geom)]
            rows.append(dict(sample_id=i,self_pairs=sc,environment_pairs=ec))
        entry=dict(reference_sha256=sha256(file),sample_count=len(q),self_colliding_states=sum(bool(r['self_pairs']) for r in rows),
            environment_colliding_states=sum(bool(r['environment_pairs']) for r in rows),query_seconds=time.perf_counter()-began)
        records.append(entry);write_json(out/('samples_'+str(len(records))+'.json'),rows);print(entry,flush=True)
        write_json(out/'validation.json',dict(status='COMPLETED' if len(records)==len(a.references) else 'RUNNING',
            engine='python-fcl 0.7.0.8',kinematics='independent SerialRobot NumPy/SciPy URDF chain',source_sha256=sha256(__file__),
            urdf_sha256=sha256(a.urdf),original_vehicle_meshes=sources,load_seconds=load_seconds,results=records,
            scope='discrete source triangle intersection; installed tool/rail/auxiliary geometry absent; no continuous safety certificate'))

if __name__=='__main__':main()
