"""Verify exact-pose comparisons and assemble private figures/replay videos."""
import json,subprocess
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
from v42_common import *

out=OUT/'visuals';out.mkdir(exist_ok=True);render=OUT/'render_compare';report=json.loads((render/'render_manifest.json').read_text())
assert report['status']=='PASSED' and len(report['frames'])==8
for scene in report['scenes']:assert scene['mesh_arrays_before']==scene['mesh_arrays_after'] and scene['source_file_unchanged']
lookup={r['key']:r for r in report['frames']};fig,axes=plt.subplots(4,2,figsize=(175/25.4,240/25.4));pairs=[]
for row,task in enumerate(['R12_W002','R12_W018','R12_W019','R22_W024']):
    old,new=[lookup[task+'_'+v] for v in ['V41','V42']]
    assert old['camera_eye']==new['camera_eye'] and old['camera_center']==new['camera_center']
    assert old['sample_index']==new['sample_index'] and old['q_sha256']!=new['q_sha256']
    for col,record in enumerate([old,new]):
        source=ROOT/record['source_npz'];assert sha(source)==record['source_npz_sha256']
        d=load(source);import hashlib
        assert hashlib.sha256(d['q'][record['sample_index']].tobytes()).hexdigest()==record['q_sha256']
        file=render/record['image'];assert sha(file)==record['image_sha256']
        with Image.open(file) as im:axes[row,col].imshow(im.copy())
        axes[row,col].axis('off');axes[row,col].set_title(f'{task}, '+('V4.1' if col==0 else 'V4.2')+f", node {record['sample_index']+1}\nSource surface distance: {record['source_surface_distance_mm']:.2f} mm",fontsize=8,loc='left')
    pairs.append(dict(task=task,same_camera=True,same_reference_node=True,old_new_q_different=True))
fig.subplots_adjust(left=.01,right=.99,bottom=.035,top=.96,hspace=.20,wspace=.02)
fig.text(.02,.01,'Same target TCP, geometry and camera in each row. Gray line: nominal TCP offset, not a physical tool.',fontsize=7)
for ext in ['png','pdf','svg']:fig.savefig(out/('V42_same_camera_clearance.'+ext),dpi=600)
plt.close(fig);videos=[]
for key in ['flow_R12_W002','flow_R12_W018','flow_R12_W019','flow_R22_W024']:
    run=OUT/'validation'/key/'isaac';ref=load(OUT/'validation'/key/'dense/reference.npz');n=len(ref['q'])
    expected=sorted(set(range(0,n,5))|{n-1});frames=sorted((run/'frames').glob('frame_*.png'))
    assert [int(p.stem.split('_')[1]) for p in frames]==expected
    for file in frames:
        with Image.open(file) as im:im.verify()
    video=run/'kinematic_replay.mp4'
    if not video.exists():
        subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-framerate','8','-pattern_type','glob','-i',str(run/'frames/frame_*.png'),
            '-c:v','libx264','-pix_fmt','yuv420p',str(video)],check=True)
    probe=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','stream=nb_frames,width,height','-of','json',str(video)]))
    assert int(probe['streams'][0]['nb_frames'])==len(frames)
    videos.append(dict(key=key,frames=len(frames),sha256=sha(video),display_fps=8,production_timing=False))
write(out/'verification.json',dict(status='PASSED',script_sha256=sha(__file__),same_pose_pairs=pairs,videos=videos,
    source_render_manifest_sha256=sha(render/'render_manifest.json'),mesh_arrays_unchanged=True,
    figures={ext:sha(out/('V42_same_camera_clearance.'+ext)) for ext in ['png','pdf','svg']}))
print('VERIFIED 8 comparison frames, 4 unchanged scenes and 4 replay videos',flush=True)
