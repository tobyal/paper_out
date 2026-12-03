"""Supplement surface queries with component-wise, bidirectional containment.

Does not close holes or fill a car cabin. Only exact-weld edge-closed components
support a positive solid-containment classification. Open components are listed
as uncertified, even when multiple ray parities agree. No source meshes change.
"""
import argparse,time,json
import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from paper_collision_common import *
from paper_collision_topology import polydata,topology

DIRECTIONS=np.array([[1,.371,.183],[.217,1,.413],[.319,.173,1],[-.613,.331,.717],[.533,-.617,.271]],float)
DIRECTIONS/=np.linalg.norm(DIRECTIONS,axis=1)[:,None]

class Query:
    def __init__(self,v,f,top,component_vertices=False):
        self.top=top;self.regions=load(top);self.poly=polydata(v,f);self.loc=vtk.vtkStaticCellLocator();self.loc.SetDataSet(self.poly);self.loc.BuildLocator()
        self.length=float(np.linalg.norm(np.ptp(v,axis=0))*3+1);self.bounds=np.array([v.min(0),v.max(0)])
        # Exact transformed vertex AABBs are needed for a necessary-condition
        # filter. Transforming local bounding-box corners overestimates bounds
        # and can incorrectly exclude a genuinely contained rotated component.
        self.component_vertices=[v[np.unique(f[self.regions['face_regions']==i].ravel())] for i in range(len(self.regions['closed']))] if component_vertices else None
    def inside(self,point,region):
        parities=[];counts=[]
        for direction in DIRECTIONS:
            points=vtk.vtkPoints();ids=vtk.vtkIdList();cell=vtk.vtkGenericCell()
            self.loc.IntersectWithLine(np.asarray(point).tolist(),(point+direction*self.length).tolist(),1e-9,points,ids,cell)
            hits=[]
            for k in range(ids.GetNumberOfIds()):
                cid=ids.GetId(k)
                if self.regions['face_regions'][cid]==region:hits.append(float(np.dot(np.asarray(points.GetPoint(k))-point,direction)))
            hits=np.sort(hits);hits=hits[hits>1e-8]
            count=int(np.sum(np.r_[True,np.diff(hits)>1e-7])) if len(hits) else 0
            counts.append(count);parities.append(count%2==1)
        return dict(inside_all_rays=all(parities),outside_all_rays=not any(parities),ambiguous=len(set(parities))>1,ray_hit_counts=counts,closed_component=bool(self.regions['closed'][region]))

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=PRIVATE/'containment');a=p.parse_args();out=a.output;out.mkdir(parents=True,exist_ok=True)
    if (out/'audit.json').exists():raise FileExistsError(out)
    fcl_report=json.loads((PRIVATE/'fcl/audit.json').read_text());selected={r['key']:r for r in fcl_report['selected']};_,frames=selection();meshes,_=robot_meshes();serial=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf')
    # Closed nested boxes validate the exact containment query, separate from industrial data.
    import trimesh
    control=trimesh.creation.box(extents=[2,2,2]);topology(control.vertices,control.faces,'control_box',out)
    checker=Query(control.vertices,control.faces,out/'control_box_regions.npz');inside=checker.inside(np.zeros(3),0);outside=checker.inside(np.array([2.,0,0]),0)
    assert inside['inside_all_rays'] and outside['outside_all_rays'];controls=dict(inside=inside,outside=outside)
    robot_queries={n:Query(d['vertices'],d['faces'],PRIVATE/'topology'/(n+'_regions.npz'),True) for n,d in meshes.items()}
    records=[];started=time.perf_counter()
    for component in VEHICLE:
        v,f,_=car_arrays(component);car=Query(v,f,PRIVATE/'topology'/(component+'_regions.npz'));del v,f
        cb=car.regions;print('LOCATOR',component,time.perf_counter()-started,flush=True)
        for frame in frames:
            d=load(ROOT/frame['source_npz']);q=d['q'][frame['sample_index']];C_B=d['T_C_B0'];transforms=serial.transforms(q)[0]
            for name in NAMES:
                source_pair=next(p for p in selected[frame['key']]['environment_pairs'] if p['link']==name and p['car']==component)
                if source_pair['source_surface_intersection']:continue
                query=robot_queries[name];rb=query.regions;T=C_B@transforms[name]@meshes[name]['origin'];inv=np.linalg.inv(T)
                world=[v@T[:3,:3].T+T[:3,3] for v in query.component_vertices]
                rlo=np.array([v.min(0) for v in world]);rhi=np.array([v.max(0) for v in world])
                for ri in range(len(rb['closed'])):
                    # If two connected surfaces do not intersect, one seed per
                    # connected source component tests whole-component inclusion.
                    possible=np.flatnonzero(np.all(cb['bbox_min']<=rlo[ri]+1e-9,axis=1)&np.all(cb['bbox_max']>=rhi[ri]-1e-9,axis=1))
                    point=rb['seeds'][ri]@T[:3,:3].T+T[:3,3]
                    for ci in possible:
                        result=car.inside(point,int(ci));records.append(dict(key=frame['key'],link=name,car=component,direction='robot_component_in_car_component',robot_component=ri,car_component=int(ci),**result))
                for ci in range(len(cb['closed'])):
                    possible=np.flatnonzero(np.all(rlo<=cb['bbox_min'][ci]+1e-9,axis=1)&np.all(rhi>=cb['bbox_max'][ci]-1e-9,axis=1))
                    point=cb['seeds'][ci]@inv[:3,:3].T+inv[:3,3]
                    for ri in possible:
                        result=query.inside(point,int(ri));records.append(dict(key=frame['key'],link=name,car=component,direction='car_component_in_robot_component',robot_component=int(ri),car_component=ci,**result))
            write(out/'partial.json',dict(records=records));print('TESTED',component,frame['key'],'candidate_components',len(records),flush=True)
        del car
    positives=[r for r in records if r['closed_component'] and r['inside_all_rays']]
    open_inside=[r for r in records if not r['closed_component'] and r['inside_all_rays']]
    ambiguous=[r for r in records if r['ambiguous']]
    report=dict(status='COMPLETED',script_sha256=sha(__file__),method='Bidirectional connected-component inclusion, AABB necessary-condition filtering, five non-axis ray parity tests using independent VTK cell locator; no hole closure',
        controls=controls,selected_configurations=len(frames),tested_component_pairs=len(records),confirmed_closed_component_containments=positives,
        open_component_inside_indications=open_inside,ambiguous_ray_results=ambiguous,records=records,seconds=time.perf_counter()-started,
        limitation='Open/nonmanifold components and degenerate surfaces do not establish a globally valid solid boundary; no general solid-clearance or continuous-motion certificate.')
    write(out/'audit.json',report);print('COMPLETE',len(positives),len(open_inside),len(ambiguous),flush=True)

if __name__=='__main__':main()
