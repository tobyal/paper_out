"""Resolve ambiguous open-mesh rays only with a geometric separating plane.

Robot convex hull planes are used as outer bounds, never substituted collision
geometry. If every vertex of the queried car component lies strictly outside
one supporting plane, that entire component is disjoint from any robot solid
contained in that hull. Otherwise the original ambiguity remains unresolved.
"""
import json
import numpy as np
from scipy.spatial import ConvexHull
from v42_common import *
from paper_collision_common import PRIVATE

report=json.loads((OUT/'containment_flow/audit.json').read_text());ambiguous=[r for r in report['records'] if r['ambiguous']]
meshes,_=robot_meshes();robot=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');results=[]
for c in VEHICLE:
    selected=[r for r in ambiguous if r['car']==c]
    if not selected:continue
    v,f,source=car_arrays(c);top=load(PRIVATE/'topology'/(c+'_regions.npz'))
    for row in selected:
        assert row['direction']=='car_in_robot'
        key=row['key'];audit=OUT/'audit_flow'/key;summary=json.loads((audit/'summary.json').read_text());queries=load(audit/'queries.npz');data=load(ROOT/summary['identity']['path'])
        q=queries['q'][row['sample']];d=meshes[row['link']];T=data['T_C_B0']@robot.transforms(q)[0][row['link']]@d['origin'];inv=np.linalg.inv(T)
        indices=np.unique(f[top['face_regions']==row['inner_region']].ravel());points=v[indices]@inv[:3,:3].T+inv[:3,3]
        hull=ConvexHull(d['vertices']);equations=hull.equations
        separation=(points@equations[:,:3].T+equations[:,3]).min(0);best=int(separation.argmax());gap=float(separation[best])
        record=dict(original=row,query_sha256=sha(audit/'queries.npz'),component_vertices=len(points),
            separating_plane_min_gap_mm=gap*1000,resolved_disjoint_by_supporting_plane=gap>1e-8,
            robot_mesh_sha256=d['source_sha256'],car_source_sha256=source['source_sha256'])
        results.append(record);print(record,flush=True)
write(OUT/'containment_resolutions.json',dict(status='COMPLETED',script_sha256=sha(__file__),results=results,
    interpretation='Strict separating-plane witness for all vertices, hence all triangles, of the ambiguous car component versus the convex hull outer bound of the entire robot link; no mesh repair or hole filling.'))
