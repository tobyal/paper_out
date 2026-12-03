"""Verify final figure-only revision: formats, unchanged data and exact saved nodes."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
PUBLIC=ROOT/'results/paper_final';PRIVATE=ROOT/'results/paper_final_private'
OLD=ROOT/'results/paper_figures';OLD_PRIVATE=ROOT/'results/paper_figures_private'
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--render-dir',type=Path,required=True);a=p.parse_args()
    render=a.render_dir.resolve();m=json.loads((render/'render_manifest.json').read_text())
    n=json.loads((PUBLIC/'figure_verification.json').read_text())
    d=json.loads((PUBLIC/'diagram_verification.json').read_text())
    g=json.loads((PRIVATE/'diagram_geometry_verification.json').read_text())
    assert m['status']==n['status']==d['status']=='PASSED'
    for report,script in [(m,'render_final_paper.py'),(n,'final_paper_experiments.py'),(d,'final_paper_diagrams.py')]:
        assert report['script_sha256']==sha(ROOT/'scripts'/script)
    for path,digest in (n['sources']|d['source_hashes']).items():assert sha(ROOT/path)==digest,path
    assert sha(ROOT/d['context']['numbering_image'])==d['context']['numbering_image_sha256']
    assert g['render_manifest_sha256']==sha(render/'render_manifest.json')
    assert g['kinematics']['chain_max_fk_difference_mm']<1e-6
    assert g['kinematics']['urdf_sha256']==m['urdf_sha256']==sha(ROOT/'assets/assumption_robot/robot.urdf')
    # Prove this is a visual revision of the earlier delivery, not new statistics.
    csv_files=sorted(OLD.glob('*.csv'));assert len(csv_files)==13
    for f in csv_files:assert sha(f)==sha(PUBLIC/f.name),f.name
    old_delivery=json.loads((OLD_PRIVATE/'DELIVERY.json').read_text())
    old_manifest=json.loads((OLD_PRIVATE/old_delivery['selected_render_directory']/'render_manifest.json').read_text())
    old_frames={f['key']:f for f in old_manifest['frames']}
    frames={f['key']:f for f in m['frames']};assert len(frames)==11
    for key,f in frames.items():
        for path_key,hash_key in [('source_scene','source_scene_sha256'),('source_npz','source_npz_sha256')]:
            assert sha(ROOT/f[path_key])==f[hash_key],key
        assert sha(render/f['image'])==f['image_sha256']
        assert f['usd_fk_position_difference_mm']<1e-6 and f['usd_fk_rotation_difference_deg']<1e-6
        assert f['saved_pose_difference_mm']<.05 and f['saved_pose_difference_deg']<.05
        with Image.open(render/f['image']) as im:assert im.size==(1800,1200)
        old=old_frames.get(key,old_frames['R11_W002_middle'])
        for field in ['source_npz_sha256','sample_index','sample_count','q_sha256']:assert f[field]==old[field],(key,field)
    for s in m['scenes']:
        assert s['mesh_arrays_before']==s['mesh_arrays_after'] and s['source_file_unchanged']
        assert s['mesh_arrays_before']['mesh_count']==17
    for task in ['R12_W005','R22_W024']:
        off=frames[task+'_mesh_off'];on=frames[task+'_mesh_on']
        for k in ['camera_eye','camera_center','sample_index']:assert off[k]==on[k]
        assert off['environment_colliding_states']==off['sample_count'] and on['environment_colliding_states']==0
        assert off['highlighted_links']==['link_4'] and on['highlighted_links']==[]
    for task in ['R11_W002','R22_W024']:
        fs=[frames[task+'_'+phase] for phase in ['start','middle','end']];count=fs[0]['sample_count']
        assert [f['sample_index'] for f in fs]==[0,count//2,count-1]
        assert len({tuple(f['camera_eye']) for f in fs})==len({tuple(f['camera_center']) for f in fs})==1
    sizes={'M1_station_single_robot_path':(175,135),'M2_seven_dof_frames':(175,124),'M3_planning_framework':(175,166),
        'E2_01_budget_success':(175,72),'E2_02_paired_runtime':(85,105),
        'E3_01_optimization_ablation':(175,75),'E3_02_W004_optimization_trace':(175,150),
        'E4_01_mesh_performance':(175,83),'E4_02_mesh_configuration_cases':(175,120),
        'E5_01_isaac_motion':(175,97),'E5_02_isaac_errors':(175,84),'E5_03_tcp_paths_optional':(175,91)}
    private_names=['M1_station_single_robot_path','M2_seven_dof_frames','E4_02_mesh_configuration_cases','E5_01_isaac_motion','E5_03_tcp_paths_optional']
    artifacts=[]
    for name,mm in sizes.items():
        private=name in private_names;base=PRIVATE if private else PUBLIC
        for ext in ['png','pdf','svg']:
            f=base/(name+'.'+ext);assert f.stat().st_size>1000
            if name=='E5_03_tcp_paths_optional':assert sha(f)==sha(OLD_PRIVATE/f.name)
            if ext=='png':
                with Image.open(f) as im:
                    assert all(abs(px-size/25.4*600)<2 for px,size in zip(im.size,mm)),name
                    assert all(abs(v-600)<.1 for v in im.info['dpi']);im.verify()
            elif ext=='pdf':assert f.read_bytes().startswith(b'%PDF-')
            else:
                svg=ET.parse(f).getroot();ns='{http://www.w3.org/2000/svg}'
                assert len(svg.findall('.//'+ns+'text'))>0
                assert bool(svg.findall('.//'+ns+'image'))==(private and name!='E5_03_tcp_paths_optional')
            artifacts.append(dict(path=f.relative_to(ROOT).as_posix(),privacy='PRIVATE' if private else 'PUBLIC',bytes=f.stat().st_size,sha256=sha(f)))
    report=dict(status='PASSED',required_figure_groups=11,optional_figure_groups=1,figure_format_files=36,
        public_groups=7,private_groups=5,formats=['PDF','SVG','PNG'],png_dpi=600,
        new_algorithm_experiments=0,new_training_runs=0,new_planning_runs=0,
        unchanged_previous_CSV_files={f.name:sha(f) for f in csv_files},
        frozen_numeric_source_files_unchanged=len(n['sources']),algorithm_source_files_unchanged=len(d['source_hashes']),
        exact_saved_node_renders=11,same_camera_within_each_comparison=True,source_mesh_arrays_unchanged=True,
        max_usd_vs_fk_position_difference_mm=max(f['usd_fk_position_difference_mm'] for f in frames.values()),
        max_usd_vs_fk_rotation_difference_deg=max(f['usd_fk_rotation_difference_deg'] for f in frames.values()),
        render_manifest_sha256=sha(render/'render_manifest.json'),artifacts=artifacts)
    (PUBLIC/'delivery_verification.json').write_text(json.dumps(report,indent=2))
    (PRIVATE/'DELIVERY.json').write_text(json.dumps(dict(status='PASSED',selected_render_directory=render.name,
        render_manifest_sha256=sha(render/'render_manifest.json'),private_figures=private_names,
        scope='Private nominal-simulation figure assets; local/server only; not for public upload'),indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ['artifacts','unchanged_previous_CSV_files']},indent=2))

if __name__=='__main__':main()
