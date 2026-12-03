"""Read-only connected-component closure audit; does not repair source meshes."""
import argparse,time
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray,vtk_to_numpy
from paper_collision_common import *

def polydata(v,f):
    p=vtk.vtkPoints();p.SetData(numpy_to_vtk(np.asarray(v,float),deep=True))
    cells=vtk.vtkCellArray();cells.SetData(numpy_to_vtkIdTypeArray(np.arange(0,(len(f)+1)*3,3,dtype=np.int64),deep=True),numpy_to_vtkIdTypeArray(np.asarray(f,np.int64).ravel(),deep=True))
    poly=vtk.vtkPolyData();poly.SetPoints(p);poly.SetPolys(cells)
    ids=numpy_to_vtkIdTypeArray(np.arange(len(f),dtype=np.int64),deep=True);ids.SetName('OriginalFaceId');poly.GetCellData().AddArray(ids)
    return poly

def topology(v,f,name,out):
    started=time.perf_counter();poly=polydata(v,f)
    clean=vtk.vtkCleanPolyData();clean.SetInputData(poly);clean.PointMergingOn();clean.ToleranceIsAbsoluteOn();clean.SetAbsoluteTolerance(0.)
    clean.ConvertPolysToLinesOff();clean.ConvertLinesToPointsOff();clean.ConvertStripsToPolysOff();clean.Update()
    connect=vtk.vtkPolyDataConnectivityFilter();connect.SetInputConnection(clean.GetOutputPort());connect.SetExtractionModeToAllRegions();connect.ColorRegionsOn();connect.Update();result=connect.GetOutput()
    region_array=result.GetPointData().GetArray('RegionId');assert region_array is not None
    point_regions=vtk_to_numpy(region_array).astype(int);vertices=vtk_to_numpy(result.GetPoints().GetData())
    cells=vtk_to_numpy(result.GetPolys().GetData()).reshape(-1,4);assert np.all(cells[:,0]==3);faces=cells[:,1:]
    face_regions=point_regions[faces[:,0]];assert np.all(point_regions[faces]==face_regions[:,None])
    n=connect.GetNumberOfExtractedRegions();counts=np.bincount(face_regions,minlength=n)
    original_ids=vtk_to_numpy(result.GetCellData().GetArray('OriginalFaceId')).astype(int);raw_regions=np.full(len(f),-1,np.int32);raw_regions[original_ids]=face_regions
    low=np.full((n,3),np.inf);high=np.full((n,3),-np.inf);np.minimum.at(low,point_regions,vertices);np.maximum.at(high,point_regions,vertices)
    unique,first=np.unique(point_regions,return_index=True);assert np.array_equal(unique,np.arange(n));seeds=vertices[first]
    bad_counts=np.zeros(n,np.int64);edge_counts={}
    for kind in ['boundary','nonmanifold']:
        edge=vtk.vtkFeatureEdges();edge.SetInputData(result);edge.FeatureEdgesOff();edge.ManifoldEdgesOff();edge.ColoringOff()
        edge.SetBoundaryEdges(kind=='boundary');edge.SetNonManifoldEdges(kind=='nonmanifold');edge.Update();e=edge.GetOutput();edge_counts[kind]=e.GetNumberOfCells()
        if e.GetNumberOfCells():
            labels=vtk_to_numpy(e.GetPointData().GetArray('RegionId')).astype(int);lines=vtk_to_numpy(e.GetLines().GetData()).reshape(-1,3);assert np.all(lines[:,0]==2)
            bad_counts+=np.bincount(labels[lines[:,1]],minlength=n)
    closed=(bad_counts==0)&(counts>=4)
    regions=[dict(id=i,triangles=int(counts[i]),closed_edge_manifold=bool(closed[i]),bad_edges=int(bad_counts[i]),bbox_min=low[i].tolist(),bbox_max=high[i].tolist(),seed=seeds[i].tolist()) for i in range(n)]
    np.savez_compressed(out/(name+'_regions.npz'),face_regions=raw_regions,bbox_min=low,bbox_max=high,seeds=seeds,closed=closed,triangles=counts)
    report=dict(name=name,source_vertices=len(v),source_triangles=len(f),exact_welded_vertices=len(vertices),analysis_triangles=len(faces),removed_degenerate_faces=int((raw_regions<0).sum()),
        components=n,closed_components=int(closed.sum()),open_or_nonmanifold_components=int((~closed).sum()),closed_component_triangles=int(counts[closed].sum()),
        boundary_edges=edge_counts['boundary'],nonmanifold_edges=edge_counts['nonmanifold'],regions=regions,seconds=time.perf_counter()-started,
        scope='Exact-coordinate vertex welding for topology only; source collision/render arrays remain unchanged. Edge closure is not a full CAD solid-validity certificate.')
    write(out/(name+'.json'),report);print('TOPOLOGY',json.dumps({k:v for k,v in report.items() if k!='regions'}),flush=True)
    return report

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=PRIVATE/'topology');p.add_argument('--only-robot',action='store_true');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    meshes,_=robot_meshes();reports=[]
    for name,d in meshes.items():
        if (a.output/(name+'.json')).exists():reports.append(json.loads((a.output/(name+'.json')).read_text()));continue
        reports.append(topology(d['vertices'],d['faces'],name,a.output))
    if not a.only_robot:
        for c in VEHICLE:
            if (a.output/(c+'.json')).exists():reports.append(json.loads((a.output/(c+'.json')).read_text()));continue
            v,f,_=car_arrays(c);reports.append(topology(v,f,c,a.output));del v,f
    write(a.output/'audit.json',dict(status='COMPLETED',script_sha256=sha(__file__),meshes=[{k:v for k,v in r.items() if k!='regions'} for r in reports]))

if __name__=='__main__':main()
