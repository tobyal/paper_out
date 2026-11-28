"""Reused W005 mechanism evidence; publish errors, keep joint/TCP coordinates private."""
from pathlib import Path
import csv,hashlib
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from industrial_cppflow.io import read_json,write_json,sha256
from industrial_cppflow.geometry import tool_poses


def render_case(task,base,audit,generation):
    public=Path('results/aggregate/v4');private=Path('results/v4/figures');public.mkdir(parents=True,exist_ok=True);private.mkdir(parents=True,exist_ok=True)
    tag='W005' if task=='R12_W005' else task
    independent=read_json(audit/'validation.json')['results'];records=[];values={};identity={}
    for variant in ['mesh_off','mesh_on']:
        run=base/variant;digest=sha256(run/'path.npz');index=next(i for i,r in enumerate(independent) if r['reference_sha256']==digest)
        samples=read_json(audit/('samples_'+str(index+1)+'.json'));metric=read_json(run/'metrics.json')
        with np.load(run/'path.npz') as data:values[variant]={key:data[key] for key in data.files}
        q=values[variant]['q'];normalized=np.r_[0,np.maximum(np.abs(np.diff(q[:,0]))/.02,np.rad2deg(np.abs(np.diff(q[:,1:],axis=0))).max(1)/7)]
        assert len(samples)==len(q)
        for i,sample in enumerate(samples):
            records.append(dict(variant=variant,sample_id=i,environment_collision=bool(sample['environment_pairs']),
                self_collision=bool(sample['self_pairs']),tcp_position_error_mm=metric['per_sample_pos_err_mm'][i],
                tcp_rotation_error_deg=metric['per_sample_rot_err_deg'][i],normalized_adjacent_change=float(normalized[i])))
        identity[variant]=dict(path_sha256=digest,metrics_sha256=sha256(run/'metrics.json'),
            independent_samples_sha256=sha256(audit/('samples_'+str(index+1)+'.json')),
            environment_colliding_states=sum(bool(s['environment_pairs']) for s in samples))
    assert np.array_equal(values['mesh_off']['target'],values['mesh_on']['target'])
    assert np.array_equal(values['mesh_off']['T_F_TCP'],values['mesh_on']['T_F_TCP'])
    assert not np.array_equal(values['mesh_off']['q'],values['mesh_on']['q'])
    write_json(public/(tag+'_mechanism_identity.json'),dict(generation=generation,task=task,
        same_reference_target_and_tool=True,different_joint_paths=True,inputs=identity,
        target_sha256=hashlib.sha256(values['mesh_on']['target'].tobytes()).hexdigest(),
        scope='Same target path, different configurations; discrete main-chain/vehicle triangle intersections, no tool/rail or continuous-sweep claim'))
    with (public/(tag+'_mechanism_metrics.csv')).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]),lineterminator='\n');w.writeheader();w.writerows(records)
    fig,axes=plt.subplots(3,1,figsize=(8,6),sharex=True)
    for name,label,color in [('mesh_off','Post-check only','#ef6c00'),('mesh_on','Mesh feedback','#1565c0')]:
        rows=[r for r in records if r['variant']==name];x=[r['sample_id'] for r in rows]
        axes[0].step(x,[int(r['environment_collision']) for r in rows],where='mid',label=label,color=color)
        axes[1].semilogy(x,[max(r['tcp_position_error_mm'],1e-8) for r in rows],color=color)
        axes[2].plot(x,[r['normalized_adjacent_change'] for r in rows],color=color)
    axes[0].set(ylabel='Vehicle intersection',ylim=(-.1,1.1),yticks=[0,1]);axes[0].legend(loc='center right')
    axes[1].axhline(.1,color='k',ls=':');axes[1].set(ylabel='TCP position error (mm)')
    axes[2].axhline(1,color='k',ls=':');axes[2].set(xlabel='Original planning node',ylabel='Normalized joint change')
    fig.suptitle(task+': unchanged TCP reference; independent FCL; '+generation)
    fig.tight_layout();fig.savefig(public/(tag+'_mesh_feedback.png'),dpi=200);fig.savefig(public/(tag+'_mesh_feedback.pdf'));plt.close(fig)
    fig,axes=plt.subplots(4,2,figsize=(11,9),sharex=True);axes=axes.ravel()
    for j in range(7):
        for name,label in [('mesh_off','Post-check only'),('mesh_on','Mesh feedback')]:
            q=values[name]['q'];axes[j].plot(q[:,j] if j==0 else np.rad2deg(q[:,j]),label=label)
        axes[j].set_ylabel('Rail (m)' if j==0 else 'Joint '+str(j)+' (deg)')
    axes[7].axis('off');axes[0].legend();axes[6].set_xlabel('Planning node');fig.suptitle('PRIVATE: same-reference alternative joint paths, '+task)
    fig.tight_layout();fig.savefig(private/(tag+'_joint_paths_private.png'),dpi=200);fig.savefig(private/(tag+'_joint_paths_private.pdf'));plt.close(fig)
    fig=plt.figure(figsize=(8,6));ax=fig.add_subplot(projection='3d')
    data=values['mesh_on'];reference=tool_poses(data['target'],data['T_F_TCP'])
    ax.plot(*reference[:,:3].T,'k-',label='Reference TCP',linewidth=2)
    for name,label in [('mesh_off','Post-check only'),('mesh_on','Mesh feedback')]:
        actual=tool_poses(values[name]['actual'],values[name]['T_F_TCP']);ax.plot(*actual[:,:3].T,'--',label=label)
    ax.set(xlabel='B0 X (m)',ylabel='B0 Y (m)',zlabel='B0 Z (m)',title='PRIVATE: '+task+' TCP reference and independently evaluated paths')
    ax.legend();fig.tight_layout();fig.savefig(private/(tag+'_TCP_overlay_private.png'),dpi=200);plt.close(fig)
    print(identity,flush=True)


def main():
    render_case('R12_W005',Path('results/v3/fast_r12_mesh_seed1/R12_W005'),Path('results/v3/mesh_seed1_fcl_full'),'V3 seed 1 reused')
    audit=Path('results/v4/independent_fcl/R22')
    if (audit/'validation.json').exists() and read_json(audit/'validation.json')['status']=='COMPLETED':
        render_case('R22_W024',Path('results/v4/cross_station_flow/R22_W024'),audit,'V4.1 seed 1')


if __name__=='__main__':main()
