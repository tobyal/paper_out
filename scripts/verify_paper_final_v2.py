"""Verify the final small-scope figure revision against saved source evidence."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image
from paper_final_v2_data import ROOT,load_assigned_references,sha

PUBLIC=ROOT/'results/paper_final_v2';PRIVATE=ROOT/'results/paper_final_v2_private'
OLD=ROOT/'results/paper_final';OLD_PRIVATE=ROOT/'results/paper_final_private'

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scene-dir',type=Path,required=True);a=p.parse_args();scene=a.scene_dir.resolve()
    rev=json.loads((PUBLIC/'figure_revision_verification.json').read_text());private=json.loads((PRIVATE/'revision_geometry_verification.json').read_text())
    baseline=json.loads((OLD/'delivery_verification.json').read_text());numeric=json.loads((OLD/'figure_verification.json').read_text());m=json.loads((scene/'render_manifest.json').read_text())
    assert rev['status']==baseline['status']==numeric['status']==m['status']=='PASSED'
    assert rev['script_sha256']==sha(ROOT/'scripts/paper_final_v2.py') and rev['data_reader_sha256']==sha(ROOT/'scripts/paper_final_v2_data.py')
    assert m['script_sha256']==sha(ROOT/'scripts/render_paper_final_v2_scene.py')
    for path,digest in (rev['source_hashes']|numeric['sources']).items():assert sha(ROOT/path)==digest,path
    # Framework code must be identical to the already-committed implementation.
    for path in rev['source_hashes']:
        committed=subprocess.check_output(['git','show','HEAD:'+path],cwd=ROOT)
        assert hashlib.sha256(committed).hexdigest()==sha(ROOT/path),path
    curves,paths=load_assigned_references();assert private['reference_paths']==paths
    assert json.loads((scene/'reference_path_audit.json').read_text())==paths
    assert sha(scene/'reference_path_audit.json')==m['reference_path_audit_sha256']
    assert private['scene_manifest_sha256']==sha(scene/'render_manifest.json')
    assert m['mesh_arrays_before']==m['mesh_arrays_after'] and m['mesh_arrays_before']['mesh_count']==17 and m['source_file_unchanged']
    assert sha(ROOT/m['source_scene'])==m['source_scene_sha256']
    for f in m['frames']:
        assert sha(scene/f['image'])==f['image_sha256']
        with Image.open(scene/f['image']) as im:assert list(im.size)==f['render_resolution']==[2200,1100]
    old_delivery=json.loads((OLD_PRIVATE/'DELIVERY.json').read_text());old_render=OLD_PRIVATE/old_delivery['selected_render_directory']
    reused=PRIVATE/'reused_nodes';node_manifest=json.loads((reused/'render_manifest.json').read_text())
    assert sha(reused/'render_manifest.json')==sha(old_render/'render_manifest.json')
    for f in node_manifest['frames']:
        assert sha(reused/f['image'])==sha(old_render/f['image'])==f['image_sha256']
        assert sha(ROOT/f['source_npz'])==f['source_npz_sha256']
    j=private['joint_path'];assert sha(ROOT/j['source_npz'])==j['source_npz_sha256'];assert sha(ROOT/j['measurement_npz'])==j['measurement_npz_sha256']
    with np.load(ROOT/j['source_npz']) as d:
        q=d['q'];T=d['T_C_B0'];tcp_C=d['nominal_tcp_target'][:,:3]@T[:3,:3].T+T[:3,3];mapping=d['sample_mapping']
    with np.load(ROOT/j['measurement_npz']) as d:assert np.array_equal(q,d['q'])
    assert q.shape==(418,7) and hashlib.sha256(q.tobytes()).hexdigest()==j['q_sha256']
    values=np.loadtxt(PRIVATE/'E5_04_joint_path_values.csv',delimiter=',',skiprows=1)
    assert np.array_equal(values[:,2:],np.c_[q[:,0]*1000,np.rad2deg(q[:,1:])])
    assert sha(PRIVATE/'E5_04_joint_path_values.csv')==j['csv_sha256']
    original=next(c['xyz'] for c in curves if c['task_id']=='R11_W002');i=mapping[:,0].astype(int);u=mapping[:,1,None]
    expected=(1-u)*original[i]+u*original[i+1];common_error=float(np.linalg.norm(tcp_C-expected,axis=1).max())
    assert common_error<1e-10,'Common-C all-path scene must agree with the saved single-robot reference'
    csvs=sorted(OLD.glob('*.csv'));assert len(csvs)==13
    for f in csvs:assert sha(f)==sha(PUBLIC/f.name)
    unchanged=[]
    for item in baseline['artifacts']:
        f=ROOT/item['path']
        if f.name.startswith(('M1_','M3_')):continue
        new=(PRIVATE if item['privacy']=='PRIVATE' else PUBLIC)/f.name
        assert sha(new)==item['sha256']==sha(f);unchanged.append(new.name)
    assert len(unchanged)==30
    sizes={'M1_station_single_robot_path':(175,165),'M2_seven_dof_frames':(175,124),'M3_planning_framework':(175,208),
        'E2_01_budget_success':(175,72),'E2_02_paired_runtime':(85,105),'E3_01_optimization_ablation':(175,75),
        'E3_02_W004_optimization_trace':(175,150),'E4_01_mesh_performance':(175,83),'E4_02_mesh_configuration_cases':(175,120),
        'E5_01_isaac_motion':(175,97),'E5_02_isaac_errors':(175,84),'E5_03_tcp_paths_optional':(175,91),'E5_04_joint_path_optional':(175,137)}
    privates=['M1_station_single_robot_path','M2_seven_dof_frames','E4_02_mesh_configuration_cases','E5_01_isaac_motion','E5_03_tcp_paths_optional','E5_04_joint_path_optional'];artifacts=[]
    for name,size in sizes.items():
        private_flag=name in privates;base=PRIVATE if private_flag else PUBLIC
        for ext in ['pdf','svg','png']:
            file=base/(name+'.'+ext);assert file.stat().st_size>1000
            if ext=='pdf':assert file.read_bytes().startswith(b'%PDF-')
            elif ext=='svg':
                svg=ET.parse(file).getroot();ns='{http://www.w3.org/2000/svg}';assert svg.findall('.//'+ns+'text')
                raster=name in ['M1_station_single_robot_path','M2_seven_dof_frames','E4_02_mesh_configuration_cases','E5_01_isaac_motion']
                assert bool(svg.findall('.//'+ns+'image'))==raster
            else:
                with Image.open(file) as im:
                    assert all(abs(v-600)<.1 for v in im.info['dpi'])
                    assert all(abs(p-mm/25.4*600)<2 for p,mm in zip(im.size,size));im.verify()
            artifacts.append(dict(path=file.relative_to(ROOT).as_posix(),privacy='PRIVATE' if private_flag else 'PUBLIC',bytes=file.stat().st_size,sha256=sha(file)))
    report=dict(status='PASSED',required_figure_groups=11,optional_figure_groups=2,figure_format_files=39,public_groups=7,private_groups=6,
        png_dpi=600,unchanged_figure_format_files=unchanged,unchanged_experimental_CSV_files=13,
        assigned_reference_path_counts=paths['counts'],assigned_reference_path_total=162,reference_source_files_unchanged=len(paths['sources']),
        frozen_numeric_source_files_unchanged=len(numeric['sources']),algorithm_source_files_unchanged=len(rev['source_hashes']),
        saved_joint_curve_samples=418,common_C_vs_saved_R11_reference_max_difference_m=common_error,
        reused_exact_node_images=11,new_car_illustration_views=2,source_mesh_arrays_unchanged=True,
        new_algorithm_experiments=0,new_planning_runs=0,new_training_runs=0,new_physics_replays=0,
        scene_manifest_sha256=sha(scene/'render_manifest.json'),artifacts=artifacts)
    (PUBLIC/'delivery_verification.json').write_text(json.dumps(report,indent=2))
    (PRIVATE/'DELIVERY.json').write_text(json.dumps(dict(status='PASSED',selected_scene_directory=scene.name,reused_node_directory='reused_nodes',
        scene_manifest_sha256=sha(scene/'render_manifest.json'),private_figures=privates,scope='Private figures and saved joint values; local/server only'),indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ['artifacts','unchanged_figure_format_files']},indent=2))

if __name__=='__main__':main()
