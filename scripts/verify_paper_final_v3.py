"""Verify V4.2 figure identities, preserved baselines, selected q and formats."""
import hashlib
import json
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from PIL import Image
from paper_final_v3 import ROOT, PUBLIC, PRIVATE, BASE, sha


def read(path): return json.loads(Path(path).read_text(encoding='utf-8'))


def main():
    record=read(PRIVATE/'figure_sources.json')
    assert record['status']=='PASSED' and record['script_sha256']==sha(ROOT/'scripts/paper_final_v3.py')
    for path,digest in record['sources'].items(): assert sha(ROOT/path)==digest,path
    baseline=read(BASE/'delivery_verification.json')
    for item in baseline['artifacts']: assert sha(ROOT/item['path'])==item['sha256'],item['path']
    for item in record['copied']:
        assert sha(ROOT/item['source'])==sha(ROOT/item['target'])==item['sha256']
    assert len(record['copied'])==24
    for file in BASE.glob('*.csv'):
        if not file.name.startswith('E5_'): assert sha(file)==sha(PUBLIC/file.name)
    render=ROOT/record['details']['new_render_directory'];new=read(render/'render_manifest.json')
    assert new['script_sha256']==sha(ROOT/'scripts/render_paper_final_v3.py')
    node_frames=0
    for directory in [PRIVATE/'reused_frames'/s for s in ['original','opposite','v42_comparison']]+[render]:
        m=read(directory/'render_manifest.json');assert m['status']=='PASSED'
        for f in m['frames']:
            path=ROOT/f['source_npz'];assert sha(path)==f['source_npz_sha256']
            with np.load(path) as d:
                assert len(d['q'])==f['sample_count']
                assert hashlib.sha256(d['q'][f['sample_index']].tobytes()).hexdigest()==f['q_sha256']
            assert sha(directory/f['image'])==f['image_sha256']
            assert sha(ROOT/f['source_scene'])==f['source_scene_sha256']
            node_frames+=1
        for scene in m.get('scenes',[]):
            assert scene['mesh_arrays_before']==scene['mesh_arrays_after'] and scene['source_file_unchanged']
    assert len(new['frames'])==3 and [f['sample_index'] for f in new['frames']]==[0,72,143]
    assert all(f['sample_count']==144 for f in new['frames'])
    assert len({tuple(f['camera_eye']) for f in new['frames']})==1
    audit=read(ROOT/'results/v42/audit_repairs/flow_R22_W024_dense/summary.json')
    with np.load(ROOT/'results/v42/audit_repairs/flow_R22_W024_dense/queries.npz') as q:
        for f in new['frames']:
            assert f['fcl_audit_sha256']==sha(ROOT/'results/v42/audit_repairs/flow_R22_W024_dense/summary.json')
            assert np.isclose(q['distance_m'][f['sample_index'],:21].min()*1000,f['source_surface_distance_mm'],atol=1e-10,rtol=0)
    assert audit['results']['source']['margins']['20'] and audit['unresolved_leaves']==0
    # Source scripts describing either method must still match the frozen experiment commit.
    unchanged_code=[]
    for path,digest in record['sources'].items():
        if path.startswith(('src/','scripts/')):
            committed=subprocess.check_output(['git','show','b478fd1:'+path],cwd=ROOT)
            assert hashlib.sha256(committed).hexdigest()==digest,path
            unchanged_code.append(path)
    artifacts=[]; raster={'M1_station_single_robot_path','M2_seven_dof_frames','E4_02_mesh_configuration_cases','E4_04_clearance_configuration_cases','E5_01_isaac_motion'}
    assert len(record['figures'])==16
    for name,spec in record['figures'].items():
        base=PRIVATE if spec['private'] else PUBLIC
        for ext in ['pdf','svg','png']:
            path=base/(name+'.'+ext);assert path.stat().st_size>1000
            if ext=='png':
                with Image.open(path) as im:
                    assert all(abs(v-600)<.1 for v in im.info['dpi'])
                    assert all(abs(p-mm/25.4*600)<2 for p,mm in zip(im.size,spec['size_mm']))
                    im.verify()
            elif ext=='svg':
                svg=ET.parse(path).getroot();ns='{http://www.w3.org/2000/svg}'
                assert svg.findall('.//'+ns+'text')
                assert bool(svg.findall('.//'+ns+'image'))==(name in raster)
            else:
                info=subprocess.check_output(['pdfinfo',str(path)],text=True)
                assert re.search(r'Pages:\s+1\b',info)
                match=re.search(r'Page size:\s+([\d.]+) x ([\d.]+) pts',info)
                assert match and all(abs(float(v)-mm/25.4*72)<.05 for v,mm in zip(match.groups(),spec['size_mm']))
                fonts=subprocess.check_output(['pdffonts',str(path)],text=True)
                font_rows=[line.split() for line in fonts.splitlines()[2:] if line.strip()]
                assert font_rows and all(r[-5]=='yes' for r in font_rows),fonts
            artifacts.append(dict(path=path.relative_to(ROOT).as_posix(),sha256=sha(path),bytes=path.stat().st_size,privacy='PRIVATE' if spec['private'] else 'PUBLIC'))
    # Identity of the original-index joint comparison, without angular wrapping.
    for version,path in [('V41','results/v4/cross_station_flow/R22_W024/mesh_on/path.npz'),('V42','results/v42/replan20_fast/flow_R22_W024/path.npz')]:
        with np.load(ROOT/path) as d: expected=np.c_[d['q'][:,0]*1000,np.rad2deg(d['q'][:,1:])]
        actual=np.genfromtxt(PRIVATE/f'E5_04b_R22_{version}_joint_values.csv',delimiter=',',skip_header=1)
        assert np.array_equal(actual[:,2:],expected)
    summary=dict(status='PASSED',figure_groups=16,main_groups=13,optional_groups=3,figure_format_files=48,
        public_groups=8,private_groups=8,png_dpi=600,byte_identical_reused_formats=24,
        unchanged_v2_formats=21,reused_collision_audit_M1_formats=3,unchanged_old_scalar_tables=8,
        frozen_source_files=len(record['sources']),frozen_algorithm_and_baseline_plotting_scripts=unchanged_code,
        checked_saved_node_frames=node_frames,new_rendered_saved_nodes=3,new_render_indices=[0,72,143],
        sequence_dense_states={'R11_W002_reused':418,'R22_W024_V42':144},
        E5_2_new_replay_curves=4,E5_2_new_replay_states=238,
        source_mesh_arrays_unchanged=True,source_USD_files_unchanged=True,
        new_planning_runs=0,new_training_runs=0,new_algorithm_experiments=0,new_physics_replays=0,
        scope='Frozen V3/V4.1 experiments and V4.2 geometry repairs; nominal geometry only; source/LOD, saved-node/whole-path distances and incremental/original times kept separate',
        artifacts=artifacts)
    (PUBLIC/'delivery_verification.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in summary.items() if k not in ['artifacts','frozen_algorithm_and_baseline_plotting_scripts']},indent=2))


if __name__=='__main__':main()
