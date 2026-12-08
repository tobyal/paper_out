"""Replay the longest final accepted command sequence per robot, then encode."""
import time,subprocess
from v5_common import *
while not (OUT/'dense_rescues_completed.json').exists():time.sleep(5)
subprocess.run(['envs/planning/bin/python','scripts/analyze_v5.py'],check=True)
selected=read(OUT/'final_selection.json')['selection'];entries=[]
for robot in ['R11','R12','R21','R22']:
    row=max((r for r in selected if r['task'].startswith(robot)),key=lambda r:(r['states'],r['task']))
    entries.append(dict(task=row['task'],reference=row['dense_reference'],reference_sha256=row['reference_sha256'],
        output='results/v5/representative_replays/'+row['task']+'/isaac',capture_stride=5,final_version=row['version'],states=row['states']))
queue=dict(complete=True,selection_policy='Most final accepted dense command states per robot; task ID breaks ties; no geometry or camera changes',tasks=entries)
if (OUT/'representative_queue.json').exists():assert read(OUT/'representative_queue.json')==queue
else:write(OUT/'representative_queue.json',queue)
videos=[]
for entry in entries:
    out=ROOT/entry['output']
    while not (out/'validation.json').exists():time.sleep(5)
    validation=read(out/'validation.json');assert validation['status']=='PASSED' and validation['reference_sha256']==entry['reference_sha256']
    frames=sorted((out/'frames').glob('frame_*.png'));assert len(frames)>1
    (out/'video_frames.txt').write_text(''.join("file '"+str(p)+"'\n" for p in frames))
    (out/'video_label.txt').write_text(entry['task']+' | V5 nominal kinematic replay | 20 mm modeled separation\nSampled command states; display rate only, not process timing')
    video=out/'replay.mp4'
    if not video.exists():
        command=['ffmpeg','-nostdin','-v','warning','-f','concat','-safe','0','-r','10','-i',str(out/'video_frames.txt'),'-vf',
            'drawtext=textfile='+str(out/'video_label.txt')+':fontcolor=black:fontsize=18:x=16:y=16:box=1:boxcolor=white@0.8:boxborderw=6',
            '-c:v','libx264','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(video)]
        with (out/'video_encode.log').open('w') as log:subprocess.run(command,check=True,stdout=log,stderr=subprocess.STDOUT)
    probe=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-show_entries','stream=width,height,nb_read_frames,codec_name:format=duration','-of','json',str(video)]))
    assert int(probe['streams'][0]['nb_read_frames'])==len(frames)
    videos.append(dict(task=entry['task'],final_version=entry['final_version'],states=entry['states'],frames=len(frames),
        path=str(video.relative_to(ROOT)),sha256=sha(video),reference_sha256=entry['reference_sha256'],probe=probe))
write(OUT/'videos_verification.json',dict(status='ENCODED_PENDING_VISUAL_REVIEW',selection_policy=queue['selection_policy'],display_fps=10,source_sha256=sha(__file__),videos=videos))
print('FOUR REPRESENTATIVE VIDEOS ENCODED',flush=True)
