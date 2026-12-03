"""Compare actual USD visible triangles, URDF/STL, raw OBJ, and query caches."""
import time,json
import numpy as np
from scipy.spatial import cKDTree
from pxr import Usd,UsdGeom,Gf
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from paper_collision_common import *

def canonical(f):
    x=np.sort(f,axis=1);return x[np.lexsort(x.T[::-1])]
def set_matrix(p,T):
    x=UsdGeom.Xformable(p);x.ClearXformOpOrder();x.AddTransformOp(opSuffix='auditExactSavedPose').Set(Gf.Matrix4d(np.asarray(T).T.tolist()))

def main():
    out=PRIVATE/'geometry';out.mkdir(parents=True,exist_ok=True)
    if (out/'audit.json').exists():raise FileExistsError(out)
    start=time.perf_counter();meshes,_=robot_meshes();paths,frames=selection();robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');raw_reports=[]
    for c in VEHICLE:
        v,f,source=car_arrays(c);reader=vtk.vtkOBJReader();reader.SetFileName(str(ROOT/source['source']));reader.Update();poly=reader.GetOutput()
        raw_v=vtk_to_numpy(poly.GetPoints().GetData()).astype(float)*.001;cells=vtk_to_numpy(poly.GetPolys().GetData()).reshape(-1,4);assert np.all(cells[:,0]==3);raw_f=cells[:,1:]
        assert v.shape==raw_v.shape and f.shape==raw_f.shape
        posdiff=float(np.abs(v-raw_v).max());face_match=bool(np.array_equal(f,raw_f));assert posdiff<1e-6 and face_match
        lv,lf,lsource=lod_arrays(c);tree=cKDTree(v);dv=tree.query(lv,k=1,workers=4)[0]
        raw_reports.append(dict(component=c,**source,source_vertices=len(v),source_triangles=len(f),independent_OBJ_vs_cache_max_coordinate_difference_m=posdiff,
            independent_OBJ_vs_cache_indices_identical=face_match,nominal_scale_mm_to_m=.001,additional_translation_applied=False,
            visual_source=lsource,visual_vertices=len(lv),visual_triangles=len(lf),visual_vertex_to_source_vertex_max_distance_m=float(dv.max()),
            identical_visual_and_collision_triangles=False,visual_conversion_grid_mm=10))
        print('RAW_AND_LOD',json.dumps(raw_reports[-1]),flush=True);del v,f,raw_v,raw_f,reader,poly,tree
        write(out/'raw_partial.json',raw_reports)
    reports=[]
    for scene_name in sorted({f['source_scene'] for f in frames}):
        file=ROOT/scene_name;before=sha(file);stage=Usd.Stage.Open(str(file));stage.SetEditTarget(stage.GetSessionLayer());root=stage.GetDefaultPrim()
        set_matrix(root,np.eye(4));set_matrix(stage.GetPrimAtPath(str(root.GetPath())+'/Geometry'),np.eye(4))
        body_names=list(robot.transforms(np.zeros(7))[0]);bodies={n:next(p for p in stage.Traverse() if p.GetName()==n and p.IsA(UsdGeom.Xform)) for n in body_names}
        for frame in [f for f in frames if f['source_scene']==scene_name]:
            data=load(ROOT/frame['source_npz']);q=data['q'][frame['sample_index']];expected=robot.transforms(q)[0]
            for name,prim in bodies.items():set_matrix(prim,np.linalg.inv(expected.get(prim.GetParent().GetName(),np.eye(4)))@expected[name])
            B_C=np.linalg.inv(data['T_C_B0']);set_matrix(stage.GetPrimAtPath('/StationNominal'),B_C);cache=UsdGeom.XformCache();row=[]
            for prim in Usd.PrimRange.Stage(stage,Usd.TraverseInstanceProxies()):
                if not prim.IsA(UsdGeom.Mesh):continue
                v,f=usd_arrays(prim);T=np.array(cache.GetLocalToWorldTransform(prim)).T
                if str(prim.GetPath()).startswith(str(root.GetPath())+'/'):
                    parent=prim
                    while parent.IsValid() and parent.GetName() not in NAMES:parent=parent.GetParent()
                    name=parent.GetName();source=meshes[name];predT=expected[name]@source['origin'];relative=np.linalg.inv(predT)@T
                    local_v=v@relative[:3,:3].T+relative[:3,3];source_v,inverse=np.unique(source['vertices'],axis=0,return_inverse=True)
                    dist,mapping=cKDTree(source_v).query(local_v,k=1);maxerr=float(dist.max());same=bool(np.array_equal(canonical(mapping[f]),canonical(inverse[source['faces']])))
                    assert maxerr<1e-6 and same,(frame['key'],name,maxerr,same)
                    row.append(dict(path=str(prim.GetPath()),link=name,purpose=str(UsdGeom.Imageable(prim).ComputePurpose()),max_vertex_difference_m=maxerr,
                        triangle_sets_identical=same,relative_transform_max_difference=float(np.abs(relative-np.eye(4)).max()),world_scale_singular_values=np.linalg.svd(T[:3,:3],compute_uv=False).tolist()))
                elif str(prim.GetPath()).startswith('/StationNominal/'):
                    c=str(prim.GetPath()).split('/')[2];lv,lf,_=lod_arrays(c);expected_v=lv@B_C[:3,:3].T+B_C[:3,3];actual_v=v@T[:3,:3].T+T[:3,3]
                    err=float(np.abs(actual_v-expected_v).max());assert np.array_equal(f,lf) and err<1e-10
                    row.append(dict(path=str(prim.GetPath()),component=c,scene_vs_visual_asset_coordinate_difference_m=err,scene_vs_visual_asset_indices_identical=True,
                        world_scale_singular_values=np.linalg.svd(T[:3,:3],compute_uv=False).tolist()))
            assert len(row)==17
            reports.append(dict(key=frame['key'],source_npz_sha256=frame['source_npz_sha256'],q_sha256=frame['q_sha256'],stage_metres_per_unit=UsdGeom.GetStageMetersPerUnit(stage),stage_up_axis=str(UsdGeom.GetStageUpAxis(stage)),meshes=row))
            print('USD_MATCH',frame['key'],flush=True)
        assert sha(file)==before
    report=dict(status='PASSED',script_sha256=sha(__file__),source_car_geometry=raw_reports,selected_pose_checks=reports,
        conclusion='Robot visible/guide meshes match source collision triangles at all selected poses; car visible geometry matches 10 mm-grid LOD, not full source collision triangles. Units/transforms checked separately.',
        seconds=time.perf_counter()-start)
    write(out/'audit.json',report)

if __name__=='__main__':main()
