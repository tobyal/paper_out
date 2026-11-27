"""Independent replay validation against original vehicle triangle meshes.

No decimation or proxy substitution. Coordinates use the same declared nominal
transform. Main-chain vs vehicle only: omitted gun/rail/auxiliary links are listed.
"""
import argparse,time,itertools
from pathlib import Path
import numpy as np
from klampt import Geometry3D,TriangleMesh
from industrial_cppflow.robot import jrl_robot
from industrial_cppflow.io import write_json,read_json,sha256

def main():
    p=argparse.ArgumentParser();p.add_argument('--urdf',required=True);p.add_argument('--reference',required=True)
    p.add_argument('--output-root',required=True);p.add_argument('--data-root',default='data/raw/涂装工站')
    p.add_argument('--stride',type=int,default=1);p.add_argument('--budget',type=float,default=300)
    p.add_argument('--cache-root',default='assets/nominal_vehicle_cache')
    a=p.parse_args();out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True)
    with np.load(a.reference) as archive:ref={k:archive[k] for k in archive.files}
    if 'T_C_B0' not in ref:raise ValueError('Explicit nominal base transform required')
    transform=np.linalg.inv(ref['T_C_B0']);sources=['车架数模下降70.obj','底盘下降70.obj','车门数模下降70.obj']
    geometries=[];provenance=[];load_start=time.perf_counter()
    for name in sources:
        path=Path(a.data_root)/name;geom=Geometry3D();t0=time.perf_counter();source_hash=sha256(path)
        cache=Path(a.cache_root)/(source_hash+'_metres.npz');cache.parent.mkdir(parents=True,exist_ok=True)
        if cache.exists():
            with np.load(cache) as data:
                mesh=TriangleMesh();mesh.setVertices(data['vertices']);mesh.setIndices(data['indices']);geom.setTriangleMesh(mesh)
        else:
            if not geom.loadFile(str(path.resolve())):raise RuntimeError('Cannot load original mesh '+name)
            geom.transform((np.eye(3)*.001).T.reshape(-1).tolist(),[0.,0.,0.])
            mesh=geom.getTriangleMesh()
            temporary=cache.with_suffix('.tmp.npz')
            np.savez(temporary,vertices=mesh.getVertices(),indices=mesh.getIndices());temporary.replace(cache)
        geom.setCurrentTransform(transform[:3,:3].T.reshape(-1).tolist(),transform[:3,3].tolist())
        entry={'source':name,'sha256':source_hash,'geometry_type':geom.type(),'load_seconds':time.perf_counter()-t0,'cache':str(cache)}
        provenance.append(entry);geometries.append(geom);print('LOADED',entry,flush=True)
    robot=jrl_robot(a.urdf);names=['robot_base']+[f'link_{i}' for i in range(1,7)]
    indices=np.unique(np.r_[np.arange(0,len(ref['q']),a.stride),len(ref['q'])-1]);rows=[];started=time.perf_counter()
    for index in indices:
        robot.set_klampt_robot_config(ref['q'][index]);pairs=[]
        for name in names:
            link=robot._klampt_robot.link(name).geometry()
            for source,geom in zip(sources,geometries):
                if link.collides(geom):pairs.append([name,source])
        row={'sample_id':int(index),'colliding_pairs':pairs,'elapsed_s':time.perf_counter()-started}
        rows.append(row);write_json(out/'samples.json',rows);print(row,flush=True)
        if time.perf_counter()-started>a.budget:break
    completed=len(rows)==len(indices);full=completed and len(indices)==len(ref['q'])
    write_json(out/'validation.json',{'status':'EXECUTED' if completed else 'PARTIAL_BUDGET',
        'scope':'Industrial Nominal Simulation: original triangles, main robot chain vs vehicle only',
        'full_dense_path_checked':full,'requested_sample_count':len(indices),'checked_sample_count':len(rows),
        'colliding_states':sum(bool(x['colliding_pairs']) for x in rows),'collision_free_within_scope':full and not any(x['colliding_pairs'] for x in rows),
        'unit_assumption':'original numeric mm -> metres; no repeated 70mm shift','T_B0_C':transform.tolist(),
        'missing_geometry':['installed tool','physical rail','auxiliary parallel linkage'],
        'source_meshes':provenance,'source_code_sha256':sha256(__file__),'reference_sha256':sha256(a.reference),
        'load_seconds':started-load_start,'query_seconds':time.perf_counter()-started,'verified_industrial_success':False})

if __name__=='__main__':main()
