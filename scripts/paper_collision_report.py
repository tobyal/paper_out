"""Cross-check saved audit outputs and export scalar paper-collision evidence."""
import csv,itertools,json
import numpy as np
from paper_collision_common import *

def table(name,rows):
    with (PUBLIC/name).open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def main():
    PUBLIC.mkdir(parents=True,exist_ok=True)
    read=lambda p:json.loads(p.read_text())
    f=read(PRIVATE/'fcl/audit.json');k=read(PRIVATE/'klampt_c/audit.json');g=read(PRIVATE/'geometry/audit.json');t=read(PRIVATE/'topology/audit.json');c=read(PRIVATE/'containment_b/audit.json')
    assert f['status']==k['status']==t['status']==c['status']=='COMPLETED' and g['status']=='PASSED'
    assert not c['confirmed_closed_component_containments'] and not c['open_component_inside_indications'] and not c['ambiguous_ray_results']
    for report,script in [(f,'paper_collision_fcl_audit.py'),(k,'paper_collision_klampt_audit.py'),(g,'paper_collision_geometry_audit.py'),(t,'paper_collision_topology.py'),(c,'paper_collision_containment.py')]:assert report['script_sha256']==sha(ROOT/'scripts'/script)
    paths,frames=selection();rows=[];per_link=[];max_delta=0.;max_lod_delta=0.;total_queries=0
    for item,r in zip(paths,f['paths']):
        key=item['key'];assert key==r['key'] and sha(item['path'])==r['source_npz_sha256']
        a=load(PRIVATE/'fcl'/(key+'.npz'));b=load(PRIVATE/'klampt_c'/(key+'.npz'))
        assert np.array_equal(a['source_intersections'],b['intersections'])
        delta=float(np.abs(a['source_surface_distance_m']-b['surface_distance_m']).max());assert delta<1e-8
        lod_delta=float(np.abs(a['source_surface_distance_m']-a['visual_surface_distance_m']).max())
        max_delta=max(delta,max_delta);max_lod_delta=max(lod_delta,max_lod_delta);total_queries+=a['source_intersections'].size
        assert not np.any(a['source_intersections']!=a['visual_intersections'])
        if 'off' in key:assert r['source_colliding_states']==r['samples']
        else:assert r['source_colliding_states']==0
        rows.append(dict(path=key,nodes=r['samples'],source_intersecting_nodes=r['source_colliding_states'],visual_intersecting_nodes=r['visual_colliding_states'],
            source_min_surface_distance_mm=r['source_min_surface_distance_mm'],minimum_node_1based=r['minimum_node']+1,closest_link=r['minimum_pair'][0],closest_car_component=r['minimum_pair'][1],
            visual_min_surface_distance_mm=r['visual_min_surface_distance_mm'],max_FCL_Klampt_distance_difference_mm=delta*1000))
        for name,values in r['per_link'].items():per_link.append(dict(path=key,link=name,**values))
    selected=[]
    for r in f['selected']:
        closest=min(r['environment_pairs'],key=lambda x:x['source_surface_distance_mm'])
        selected.append(dict(configuration=r['key'],node_1based=r['sample_index']+1,source_surface_distance_mm=closest['source_surface_distance_mm'],closest_link=closest['link'],closest_car_component=closest['car'],
            source_intersection=any(x['source_surface_intersection'] for x in r['environment_pairs']),visual_intersection=any(x['visual_surface_intersection'] for x in r['environment_pairs'])))
    table('path_summary.csv',rows);table('per_link_summary.csv',per_link);table('published_configurations.csv',selected)
    topology_rows=[{key:r[key] for key in ['name','source_triangles','removed_degenerate_faces','components','closed_components','open_or_nonmanifold_components','boundary_edges','nonmanifold_edges']} for r in t['meshes']]
    table('mesh_topology_summary.csv',topology_rows)
    report=dict(status='PASSED_WITH_SCOPE_LIMITS',script_sha256=sha(__file__),saved_path_files=6,saved_nodes=sum(r['nodes'] for r in rows),
        nodes_note='Six saved files include original and dense versions of R22_W024; counts are not independent industrial tasks.',
        mesh_off_nodes=305,mesh_off_intersecting_nodes=305,mesh_on_nodes=876,mesh_on_intersecting_nodes=0,published_configurations=len(selected),
        environment_pair_queries_per_engine=total_queries,FCL_Klampt_intersection_disagreements=0,FCL_Klampt_max_distance_difference_mm=max_delta*1000,
        source_visual_intersection_disagreements=0,source_visual_max_pair_distance_difference_mm=max_lod_delta*1000,
        robot_USD_source_triangle_sets_identical=True,car_USD_source_triangle_sets_identical=False,
        car_visual_triangles=sum(r['visual_triangles'] for r in g['source_car_geometry']),car_collision_triangles=sum(r['source_triangles'] for r in g['source_car_geometry']),
        raw_OBJ_cache_indices_identical=True,raw_OBJ_cache_max_coordinate_difference_m=max(r['independent_OBJ_vs_cache_max_coordinate_difference_m'] for r in g['source_car_geometry']),
        USD_robot_max_vertex_difference_m=max(m['max_vertex_difference_m'] for r in g['selected_pose_checks'] for m in r['meshes'] if 'link' in m),
        Klampt_SerialRobot_link_transform_max_difference=k['klampt_serial_link_transform_max_difference'],
        containment_configurations=c['selected_configurations'],containment_candidate_component_pairs=c['tested_component_pairs'],containment_closed_candidates=sum(r['closed_component'] for r in c['records']),
        containment_positive_closed_components=0,containment_ambiguous_rays=0,containment_open_inside_indications=0,
        surface_only_containment_control=f['controls'],path_summary=rows,published_configuration_summary=selected,mesh_topology=topology_rows,
        scope='Discrete source-triangle surface results for the current paper cases are reproduced. Neither globally closed CAD solids nor complete installed robot/tool/rail geometry nor continuous motion are certified.',
        physics_note='Isaac car geometry is visual LOD; high-fidelity car collision conclusions come from the separate FCL/Klampt source-mesh checks, not PhysX visual replay.',
        new_training_runs=0,new_planning_runs=0,source_assets_modified=False,
        evidence_hashes={str(p.relative_to(ROOT)):sha(p) for p in [PRIVATE/'fcl/audit.json',PRIVATE/'klampt_c/audit.json',PRIVATE/'geometry/audit.json',PRIVATE/'topology/audit.json',PRIVATE/'containment_b/audit.json']})
    write(PUBLIC/'audit_summary.json',report)
    print(json.dumps({key:value for key,value in report.items() if key not in ['path_summary','published_configuration_summary','mesh_topology','evidence_hashes']},indent=2))

if __name__=='__main__':main()
