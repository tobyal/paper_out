"""Check final figure formats, frozen inputs, and private render provenance."""
from pathlib import Path
import argparse
import hashlib
import json
import xml.etree.ElementTree as ET
from PIL import Image

ROOT=Path(__file__).resolve().parents[1]
PUBLIC=ROOT/'results/paper_figures'
PRIVATE=ROOT/'results/paper_figures_private'

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--render-dir',type=Path,required=True);a=p.parse_args()
    render=a.render_dir.resolve();manifest=json.loads((render/'render_manifest.json').read_text())
    numeric=json.loads((PUBLIC/'figure_verification.json').read_text())
    assert numeric['status']==manifest['status']=='PASSED'
    assert numeric['script_sha256']==sha(ROOT/'scripts/paper_figures.py')
    assert manifest['script_sha256']==sha(ROOT/'scripts/paper_render_saved_paths.py')
    for path,digest in numeric['sources'].items():assert sha(ROOT/path)==digest,path
    assert len(manifest['frames'])==10 and len({f['key'] for f in manifest['frames']})==10
    for frame in manifest['frames']:
        for path_key,hash_key in [('source_scene','source_scene_sha256'),('source_npz','source_npz_sha256')]:
            assert sha(ROOT/frame[path_key])==frame[hash_key],frame['key']
        assert sha(render/frame['image'])==frame['image_sha256']
        assert frame['usd_fk_position_difference_mm']<1e-6 and frame['usd_fk_rotation_difference_deg']<1e-6
        with Image.open(render/frame['image']) as image:assert image.size==(1800,1200)
    for scene in manifest['scenes']:
        assert scene['mesh_arrays_before']==scene['mesh_arrays_after'] and scene['source_file_unchanged']
        assert scene['mesh_arrays_before']['mesh_count']==17,'Include 14 robot instance meshes plus 3 station meshes'
    for task in ['R12_W005','R22_W024']:
        frames=[f for f in manifest['frames'] if f['key'] in [task+'_mesh_off',task+'_mesh_on']]
        assert len(frames)==2 and frames[0]['sample_index']==frames[1]['sample_index']
        assert frames[0]['camera_eye']==frames[1]['camera_eye'] and frames[0]['camera_center']==frames[1]['camera_center']
        assert frames[0]['environment_colliding_states']==frames[0]['sample_count'] and frames[1]['environment_colliding_states']==0
    for task in ['R11_W002','R22_W024']:
        frames=[next(f for f in manifest['frames'] if f['key']==task+'_'+phase) for phase in ['start','middle','end']]
        n=frames[0]['sample_count'];assert [f['sample_index'] for f in frames]==[0,n//2,n-1]
        assert len({tuple(f['camera_eye']) for f in frames})==len({tuple(f['camera_center']) for f in frames})==1
        assert len({f['q_sha256'] for f in frames})==3
    sizes={'E2_01_budget_success':(175,72),'E2_02_paired_runtime':(85,105),
        'E3_01_optimization_ablation':(175,75),'E3_02_W004_optimization_trace':(175,150),
        'E4_01_mesh_performance':(175,83),'E5_02_isaac_errors':(175,84),
        'E4_02_mesh_configuration_cases':(175,126),'E5_01_isaac_motion':(175,94),
        'E5_03_tcp_paths_optional':(175,91)}
    artifacts=[]
    for name,mm in sizes.items():
        private=name in ['E4_02_mesh_configuration_cases','E5_01_isaac_motion','E5_03_tcp_paths_optional'];base=PRIVATE if private else PUBLIC
        for ext in ['png','pdf','svg']:
            file=base/(name+'.'+ext);assert file.stat().st_size>1000
            if ext=='png':
                with Image.open(file) as im:
                    assert all(abs(p-m/25.4*600)<2 for p,m in zip(im.size,mm))
                    assert all(abs(v-600)<.1 for v in im.info['dpi'])
                    im.verify()
            elif ext=='pdf':assert file.read_bytes().startswith(b'%PDF-')
            else:
                svg=ET.parse(file).getroot();ns='{http://www.w3.org/2000/svg}'
                assert len(svg.findall('.//'+ns+'text'))>0,'SVG must retain editable text'
                image_count=len(svg.findall('.//'+ns+'image'))
                assert (image_count>0)==(private and name!='E5_03_tcp_paths_optional'),'Only render compositions contain raster images'
            artifacts.append(dict(path=file.relative_to(ROOT).as_posix(),privacy='PRIVATE' if private else 'PUBLIC_SCALAR',bytes=file.stat().st_size,sha256=sha(file)))
    report=dict(status='PASSED',required_figure_groups=8,optional_figure_groups=1,formats_per_figure=['PDF','SVG','PNG'],png_dpi=600,
        source_commit=numeric['source_commit'],frozen_source_files_unchanged=len(numeric['sources']),rendered_exact_nodes=10,
        same_camera_within_each_comparison=True,mesh_arrays_unchanged=True,
        max_usd_vs_fk_position_difference_mm=max(f['usd_fk_position_difference_mm'] for f in manifest['frames']),
        max_usd_vs_fk_rotation_difference_deg=max(f['usd_fk_rotation_difference_deg'] for f in manifest['frames']),
        render_manifest_sha256=sha(render/'render_manifest.json'),artifacts=artifacts)
    (PUBLIC/'delivery_verification.json').write_text(json.dumps(report,indent=2))
    delivery=dict(status='PASSED',selected_render_directory=render.name,render_manifest_sha256=sha(render/'render_manifest.json'),
        private_figures=['E4_02_mesh_configuration_cases','E5_01_isaac_motion','E5_03_tcp_paths_optional'],
        scope='Local/server only. Do not upload CAD-derived renders or trajectories to public services.')
    (PRIVATE/'DELIVERY.json').write_text(json.dumps(delivery,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='artifacts'},indent=2))


if __name__=='__main__':main()
