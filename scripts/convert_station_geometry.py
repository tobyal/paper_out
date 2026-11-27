"""Native VTK OBJ conversion with explicit unit assumptions and cached outputs.

Creates separate visual LOD assets and local occupancy cuboid *candidates*.
Neither is accepted as a collision model without independent validation.
"""
import argparse,time
from pathlib import Path
import numpy as np
from industrial_cppflow.io import read_json,write_json,sha256,digest

def main():
    p=argparse.ArgumentParser();p.add_argument('--data-root',required=True);p.add_argument('--output-root',required=True)
    p.add_argument('--resume',action='store_true');p.add_argument('--visual-grid-mm',type=float,default=10.)
    p.add_argument('--proxy-grid-mm',type=float,default=150.);a=p.parse_args()
    import vtk
    from vtk.util.numpy_support import vtk_to_numpy
    from pxr import Usd,UsdGeom,Gf,Vt
    out=Path(a.output_root);out.mkdir(parents=True,exist_ok=True);records=[]
    # One OBJ source per component; duplicate USD versions audited, never stacked.
    sources=[('frame','车架数模下降70.obj'),('lower','底盘下降70.obj'),('doors','车门数模下降70.obj'),
             ('pvc','Hercules PVC下降70.obj'),('gun','点胶枪蔚来F2.obj')]
    for name,filename in sources:
        src=Path(a.data_root)/filename;dest=out/name;dest.mkdir(exist_ok=True)
        ident=digest({'source':sha256(src),'visual_grid':a.visual_grid_mm,'proxy_grid':a.proxy_grid_mm,'code':sha256(__file__)})
        if (dest/'manifest.json').exists():
            previous=read_json(dest/'manifest.json')
            if a.resume and previous['identity']==ident:records.append(previous);continue
            raise FileExistsError('Use new output root for a changed conversion')
        t0=time.perf_counter();reader=vtk.vtkOBJReader();reader.SetFileName(str(src));reader.Update()
        mesh=reader.GetOutput();bounds=np.array(mesh.GetBounds()).reshape(3,2).T
        if mesh.GetNumberOfPoints()==0:raise ValueError('empty OBJ')
        # LOD generation is geometry-only, deliberately no physical collision claim.
        cluster=vtk.vtkQuadricClustering();cluster.SetInputData(mesh)
        divisions=np.maximum(1,np.ceil((bounds[1]-bounds[0])/a.visual_grid_mm).astype(int))
        cluster.SetNumberOfDivisions(*map(int,divisions));cluster.UseInputPointsOn();cluster.Update()
        tri=vtk.vtkTriangleFilter();tri.SetInputConnection(cluster.GetOutputPort());tri.Update();lod=tri.GetOutput()
        points=vtk_to_numpy(lod.GetPoints().GetData()).astype('float32')*.001
        cells=vtk_to_numpy(lod.GetPolys().GetData()).reshape(-1,4)[:,1:].astype('int32')
        stage=Usd.Stage.CreateNew(str(dest/'visual.usdc'));root=UsdGeom.Xform.Define(stage,'/Asset')
        stage.SetDefaultPrim(root.GetPrim());UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
        m=UsdGeom.Mesh.Define(stage,'/Asset/Mesh');m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(cells.ravel()));m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(cells),3,dtype='int32')))
        m.CreateSubdivisionSchemeAttr('none');m.CreateDoubleSidedAttr(True)
        m.CreateDisplayColorAttr([(0.45,0.55,0.65) if name!='gun' else (.25,.3,.35)])
        stage.GetRootLayer().Save()
        # Surface occupancy cells from actual source vertices, not one car box.
        # This intentionally does not assert triangle coverage or closure safety.
        v=vtk_to_numpy(mesh.GetPoints().GetData())
        grid=np.floor(v/a.proxy_grid_mm).astype('int32');unique=np.unique(grid,axis=0)
        minbox=unique*a.proxy_grid_mm*.001;maxbox=(unique+1)*a.proxy_grid_mm*.001
        np.savez_compressed(dest/'proxy_candidates.npz',minimum_m=minbox,maximum_m=maxbox)
        source_usd=src.parent/src.stem/(src.stem+'.usd');usd_audit=None
        if source_usd.exists():
            original=Usd.Stage.Open(str(source_usd));bbox=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]).ComputeWorldBound(original.GetPseudoRoot()).ComputeAlignedRange()
            usd_audit={'declared_meters_per_unit':UsdGeom.GetStageMetersPerUnit(original),'declared_up_axis':UsdGeom.GetStageUpAxis(original),
                       'numeric_bounds':[list(bbox.GetMin()),list(bbox.GetMax())],'sha256':sha256(source_usd)}
        record={'component':name,'identity':ident,'source':str(src),'source_sha256':sha256(src),
            'source_points':mesh.GetNumberOfPoints(),'source_polygons':mesh.GetNumberOfPolys(),
            'source_bounds':bounds.tolist(),'target_bounds_m':(bounds*.001).tolist(),
            'visual_triangles':len(cells),'visual_vertices':len(points),'visual_grid_mm':a.visual_grid_mm,
            'proxy_candidates':len(unique),'proxy_grid_mm':a.proxy_grid_mm,'usd_audit':usd_audit,
            'T_source_to_target':np.diag([.001,.001,.001,1]).tolist(),
            'unit_status':'ASSUMED millimetres based on vehicle/robot dimensions; source USD centimetre declaration conflicts',
            'axis_status':'preserved numeric coordinates, ASSUMED Z-up; no repeated -70 shift or automatic Y-up rotation',
            'collision_status':'NOT_VALIDATED; visual LOD is not collider; proxy candidates require coverage/opening audits',
            'pvc_obstacle_status':'EXCLUDED_UNCONFIRMED_PROCESS_GEOMETRY' if name=='pvc' else None,
            'tool_installation':'BLOCKED' if name=='gun' else None,'formal_eligible':False,'seconds':time.perf_counter()-t0}
        write_json(dest/'manifest.json',record);records.append(record);print(name,record['source_polygons'],'->',len(cells),flush=True)
    station=Usd.Stage.CreateNew(str(out/'station_visual.usda'));root=UsdGeom.Xform.Define(station,'/Station');station.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(station,1.);UsdGeom.SetStageUpAxis(station,'Z')
    for name in ('frame','lower','doors'):
        prim=UsdGeom.Xform.Define(station,'/Station/'+name).GetPrim();prim.GetReferences().AddReference('./'+name+'/visual.usdc')
    station.GetRootLayer().Save()
    write_json(out/'manifest.json',{'status':'PASSED','scope':'geometry conversion only, physical alignment unverified','formal_eligible':False,'components':records})

if __name__=='__main__':main()
