"""Figures from actual training, heldout measurements and simulator output."""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from industrial_cppflow.io import read_json

out=Path('results/aggregate');out.mkdir(parents=True,exist_ok=True)
def save(fig,name):
    fig.tight_layout()
    for extension in ('png','pdf'):fig.savefig(out/(name+'.'+extension),dpi=200)
    plt.close(fig)

fig,ax=plt.subplots(figsize=(8,4))
for directory in sorted(Path('checkpoints').glob('abb_debug*')):
    if not (directory/'loss.csv').exists():continue
    loss=np.genfromtxt(directory/'loss.csv',delimiter=',',names=True)
    ax.plot(loss['step'],loss['validation_nll'],label=directory.name)
ax.set(xlabel='Training step',ylabel='Validation NLL',title='Actual debug training; no convergence acceptance');ax.legend();save(fig,'training_loss')
rows=[]
for file in sorted(Path('results/E1').rglob('metrics.json')):
    if file.parent.name=='run001' and file.parent.parent.name=='abb_debug':continue # known pre-Jacobian-fix run retained in raw archive
    for r in read_json(file)['results']:rows.append(dict(r,run=str(file.parent)))
fields=sorted(set().union(*(r.keys() for r in rows)))
with (out/'e1_heldout.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
fig,ax=plt.subplots(figsize=(9,4))
for run in sorted(set(r['run'] for r in rows)):
    for method in ('IKFlow_raw','IKFlow_pose_LM','uniform_pose_LM'):
        selected=sorted([r for r in rows if r['run']==run and r['method']==method],key=lambda r:r['K'])
        if selected:ax.plot([r['K'] for r in selected],[r['target_success_rate']*100 for r in selected],marker='o',label=Path(run).parent.name+' / '+method)
ax.set(xlabel='Candidates per heldout target',ylabel='Targets with valid kinematic IK (%)',xscale='log',ylim=(-2,102),title='Reconstructed model only; collisions not checked');ax.legend(fontsize=7);save(fig,'heldout_ik')
replay=Path('results/isaac_replay/cppflow_debug_1/run002/measurements.npz')
if replay.exists():
    data=np.load(replay);reference=np.load(replay.parent.parent/'reference.npz')['target'];actual=data['actual'];q=data['q']
    fig=plt.figure(figsize=(8,5));ax=fig.add_subplot(projection='3d')
    ax.plot(*reference[:,:3].T,label='Target');ax.plot(*actual[:,:3].T,'--',label='Isaac measured flange')
    ax.set(xlabel='x (m)',ylabel='y (m)',zlabel='z (m)',title='Synthetic CppFlow path, dense replay; collision NOT accepted');ax.legend();save(fig,'cppflow_isaac_path')
    fig,axes=plt.subplots(2,1,figsize=(9,6),sharex=True)
    axes[0].plot(q[:,0]);axes[0].set_ylabel('Rail position (m)')
    for j in range(1,7):axes[1].plot(np.rad2deg(q[:,j]),label=f'J{j}')
    axes[1].set(xlabel='Dense sample index (not time)',ylabel='Joint angle (deg)');axes[1].legend(ncol=6);save(fig,'cppflow_joint_path')
print('Saved actual-data figures')
