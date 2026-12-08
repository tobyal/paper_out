"""Build the eleven ori2 paper figures using frozen industrial evidence."""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import FancyBboxPatch, Rectangle
from matplotlib.ticker import MaxNLocator
import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

import paper_submission_8fig as frozen
import final_paper_diagrams as diagrams
from paper_collision_common import ROOT, load, sha
from industrial_cppflow.geometry import angular_distance, tool_poses
from industrial_cppflow.robot import SerialRobot


PRIVATE = ROOT / 'results/paper_ori2_11fig_private'
V42 = ROOT / 'results/v42'
OLD = ROOT / 'results/paper_final_v3_private'
SCENE = ROOT / 'results/paper_final_v2_private/scene_b'
POOL = ROOT / 'results/v3/fast_r12_mesh_seed1/R12_W002/candidates.npz'
REPAIR = V42 / 'replan20_fast/flow_R12_W002'
INK, BLUE, GREEN, ORANGE, GRAY = '#253745', '#426C96', '#468473', '#B36C39', '#707A82'
PURPLE, RED, PALE = '#876198', '#AC4B46', '#EBF2F6'
METHOD_LABELS = ['Flange LM', 'TCP LM', 'Bounded-scale TCP LM']
METHOD_COLORS = [ORANGE, GREEN, BLUE]
METHOD_LINES = ['--', ':', '-']
SIM_COLORS = [ORANGE, GREEN, BLUE, PURPLE]
STEMS = ['industrial_scene_robot', 'planning_framework', 'generative_candidates',
         'bounded_scale_tcp', 'geometry_reselection_intervals', 'budget_success',
         'optimization_ablation', 'difficult_path_optimization', 'clearance_sensitivity_repair',
         'mesh_clearance_configuration', 'isaac_validation']
SOURCES = frozen.SOURCES
CHECKS = {}
plt.rcParams.update({'text.color': INK, 'axes.labelcolor': INK, 'axes.titlecolor': INK,
                     'font.size': 8, 'axes.titlesize': 8.5, 'axes.labelsize': 8,
                     'xtick.labelsize': 7.4, 'ytick.labelsize': 7.4, 'legend.fontsize': 7.4})


def data(path):
    return load(frozen.source(path))


def dimensions(height):
    return (175 / 25.4, height / 25.4)


def capture(module, key, callback):
    method = getattr(module, key)
    figures = []
    setattr(module, key, lambda fig, *args, **kwargs: figures.append(fig))
    try:
        callback()
    finally:
        setattr(module, key, method)
    assert len(figures) == 1
    return figures[0]


def panel_title(ax, title):
    ax.set_title(title, loc='left', pad=7, fontweight='medium')


def arrow(ax, p, q, color=GRAY, style='-|>', **kwargs):
    ax.annotate('', q, p, arrowprops=dict(arrowstyle=style, color=color, lw=.9, **kwargs), zorder=5)


def frame_image(ax, directory, frame, title=None):
    diagrams.image_panel(ax, frame, directory, overlay=False)
    assert sha(frozen.source(directory / frame['image'])) == frame['image_sha256']
    if title:
        panel_title(ax, title)


def projection(points, frame):
    if 'camera_right' not in frame:
        # The comparison renderer logs eye/center and uses USD SetLookAt with Z up,
        # a 35 mm focal length, 36 x 24 aperture and 1800 x 1200 resolution.
        direction = np.asarray(frame['camera_eye']) - frame['camera_center']
        direction /= np.linalg.norm(direction)
        right = np.cross(-direction,[0,0,1.]); right /= np.linalg.norm(right)
        frame = dict(frame,camera_direction=direction,camera_right=right,
                     camera_up=np.cross(direction,right),tan_half_fov=[18/35,12/35],
                     render_resolution=[1800,1200])
    return frozen.v2.projection(points, frame)


def planar(points, origin, basis):
    return (np.asarray(points) - origin) @ basis.T * 1000


def fig1():
    fig = capture(frozen, 'save', frozen.scene)
    fig.set_size_inches(*dimensions(209))
    for ax in fig.axes:
        p = ax.get_position(original=True)
        ax.set_position([p.x0, .33 + .65*p.y0, p.width, .65*p.height])
    for t in list(fig.texts):
        t.remove()
    ax = fig.axes[0]
    ax.set_title('(c) ABB 6R + nominal linear axis', loc='left', fontsize=8.3, pad=6)
    ax.text(.98, .955, '590 mm nominal tool offset', transform=ax.transAxes, ha='right',va='top',
            fontsize=7.4, bbox=dict(fc='white', ec='none', alpha=.9, pad=1.6))
    ref = data('data/processed/tasks/R11_W002/path.npz')
    original = ref['raw_poses']
    mapping = ref['original_sample_indices']
    dense = ref['poses']
    assert np.allclose(dense[mapping, :3], original[:, :3])
    i, j = 2, 6
    sl = slice(mapping[i], mapping[j]+1)
    p = dense[sl, :3]
    origin = p[0]
    # Fit the view to the actual local segment. Its on-page axes remain metric.
    basis = np.linalg.svd(p - p.mean(0), full_matrices=False)[2][:2]
    if planar(p, origin, basis)[-1, 0] < 0:
        basis[0] *= -1
    ax = fig.add_axes([.105, .116, .81, .221])
    xy = planar(p, origin, basis)
    ax.plot(*xy.T, color=BLUE, lw=1.2)
    ax.scatter(*xy.T, s=8, c=BLUE, label='Interpolated node', zorder=3)
    raw = planar(original[i:j+1, :3], origin, basis)
    ax.scatter(*raw.T, s=33, facecolors='white', edgecolors=ORANGE, linewidths=1.2,
               label='Original RAPID target', zorder=5)
    length = np.ptp(xy[:, 0]) * .085
    for k in [0, len(p)//2, len(p)-1]:
        R = Rotation.from_quat(np.roll(dense[sl][k, 3:], -1)).as_matrix()
        uv = basis @ R * length
        for comp, col in zip(uv.T, [RED, GREEN, PURPLE]):
            arrow(ax, xy[k], xy[k] + comp, col)
    ax.margins(x=.15, y=.36)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set(xlabel='Local projected coordinate u (mm)', ylabel='v (mm)')
    panel_title(ax, '(d) R11_W002 · local process-path detail')
    ax.grid(alpha=.17)
    ax.yaxis.set_major_locator(MaxNLocator(4))
    fig.legend(*ax.get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.5,.035),ncol=2,frameon=False)
    fig.text(.18, .018, 'Projected TCP axes at three saved reference nodes', ha='left', fontsize=7.3)
    for x, t, col in [(.718, 'x', RED), (.77, 'y', GREEN), (.822, 'z', PURPLE)]:
        fig.text(x, .018, '→ '+t, color=col, ha='center', fontsize=7.9)
    CHECKS['fig1'] = dict(task='R11_W002', original_target_range_1based=[i+1,j+1],
                          dense_indices_0based=[int(mapping[i]),int(mapping[j])], exact_target_positions=True)
    return fig


def graph(ax, x0, y0, width, height, chosen=None, show_labels=False):
    xs = np.linspace(x0, x0 + width, 5)
    ys = np.linspace(y0, y0 + height, 3)
    for a, b in zip(xs[:-1], xs[1:]):
        for y1 in ys:
            for y2 in ys:
                ax.plot([a,b], [y1,y2], color='#C9D4DB', lw=.58, zorder=1)
    for y, color in zip(ys, [ORANGE, GREEN, BLUE]):
        ax.plot(xs, [y]*len(xs), 'o', color=color, ms=4.7, mec='white', mew=.5, zorder=3)
    if chosen is not None:
        ax.plot(xs, ys[chosen], '-o', color=INK, ms=5.5, lw=1.4, mec='white', mew=.5, zorder=4)
    if show_labels:
        for x, lab in zip(xs, ['1','2','3','…','N']):
            ax.text(x, y0-.12, lab, ha='center', va='top', fontsize=7.5)
        for i, y in enumerate(ys):
            ax.text(x0-.055, y, f'z{3-i}', ha='right', va='center', fontsize=7.5)


def fig2():
    fig = plt.figure(figsize=dimensions(155))
    ax = fig.add_axes([.02,.02,.96,.96])
    ax.set(xlim=(0,1), ylim=(0,1)); ax.axis('off')
    ax.text(.03,.969,'OFFLINE',weight='bold',color=GRAY)
    ax.text(.26,.907,'Sample 1P + 6R',ha='center',weight='bold')
    ax.text(.26,.874,'Joint limits',ha='center',color=GRAY)
    ax.text(.53,.907,'Forward kinematics',ha='center',weight='bold')
    ax.text(.53,.874,'Synthetic (q, flange pose)',ha='center',color=GRAY)
    ax.text(.82,.907,'Train conditional IKFlow',ha='center',weight='bold')
    ax.text(.82,.874,'Frozen inverse model',ha='center',color=GRAY)
    arrow(ax,(.35,.907),(.425,.907)); arrow(ax,(.645,.907),(.707,.907))
    icon = fig.add_axes([.059,.848,.085,.082]); icon.axis('off'); icon.set_aspect('equal')
    robot = SerialRobot(frozen.source('assets/assumption_robot/robot.urdf'))
    stored = data('results/v3/fast_r12_mesh_seed1/R12_W002/mesh_on/path.npz')
    stick(icon,stored['q'][0],robot,BLUE,np.array([[.82,.57,0],[-.14,.20,.969]]))
    ax.axhline(.836,color='#C9D4DB',lw=.65)
    ax.text(.03,.796,'ONLINE',weight='bold',color=GRAY)
    fl = frozen.frames(SCENE)['oblique']
    thumb = fig.add_axes([.065,.613,.27,.151]); frame_image(thumb, SCENE, fl)
    curves, _ = frozen.load_assigned_references()
    curve = next(c for c in curves if c['robot_id'] == 'R11')
    thumb.plot(*projection(curve['xyz'],fl).T, color=ORANGE, linewidth=1.2)
    ax.text(.19,.591,'Assigned TCP reference',ha='center',weight='bold')
    ax.text(.19,.559,'Discretize → flange poses',ha='center',color=GRAY)
    ax.text(.50,.704,'1',fontsize=11,color=BLUE,weight='bold',ha='center',
            bbox=dict(boxstyle='circle,pad=.28',fc=PALE,ec='none'))
    ax.text(.50,.641,'Batch inverse sampling',ha='center',weight='bold')
    ax.text(.50,.609,'One latent per sequence',ha='center',color=GRAY)
    arrow(ax,(.34,.675),(.445,.675)); arrow(ax,(.575,.675),(.67,.675))
    arrow(ax,(.82,.857),(.58,.746),color=BLUE)
    graph(ax,.71,.62,.225,.124)
    ax.text(.82,.57,'Shared candidate pool',ha='center',weight='bold')
    for x, color in [(.265, BLUE), (.748,GREEN)]:
        ax.add_patch(FancyBboxPatch((x-.22,.135),.44,.367,boxstyle='round,pad=.008',
                                    fc='#F2F7FA' if x<.4 else '#F2F7F3',ec=color,lw=.7))
        arrow(ax,(.815,.54),(x,.51),color)
    ax.text(.265,.473,'FAST KINEMATIC MODE',ha='center',color=BLUE,weight='bold')
    ax.text(.748,.473,'MESH-CONSTRAINED MODE',ha='center',color=GREEN,weight='bold')
    graph(ax,.084,.331,.143,.074,chosen=[0,0,1,1,2])
    ax.text(.155,.303,'DP',ha='center',fontsize=7.3)
    arrow(ax,(.24,.368),(.272,.368),BLUE)
    ax.plot([.294,.346,.433],[.355,.368,.358],'-o',ms=3.5,color=BLUE)
    ax.plot([.294,.346,.433],[.342,.319,.346],'--',color='#B8C6D1',lw=.8)
    ax.text(.365,.401,'2  TCP LM',ha='center',color=BLUE,weight='bold')
    ax.text(.365,.298,'Scale · cap · backtrack',ha='center',fontsize=7.2)
    ax.text(.265,.217,'TCP pose · joint limits · adjacent change',ha='center',fontsize=7.7)
    ax.text(.265,.172,'Accepted kinematic path',ha='center',weight='bold',fontsize=7.6)
    ax.text(.748,.427,'TCP refinement → mesh mask → DP',ha='center',fontsize=7.6)
    ax.text(.748,.389,'3  Clearance mask and saved-pool reselection',ha='center',
            color=GREEN,weight='bold',fontsize=7.6)
    ax.plot([.581,.655,.727,.8,.885,.919],[.334,.338,.326,.342,.329,.337],'-o',color=GREEN,ms=3.7)
    ax.plot([.581,.655,.727,.8,.885,.919],[.31,.301,.307,.293,.298,.307],'--',color=ORANGE,lw=.8)
    ax.text(.748,.266,'Reuse passing paths · reselect low-gap paths',ha='center',fontsize=7.4)
    ax.text(.748,.22,'Interval bounds + independent FCL / inclusion',ha='center',fontsize=7.6)
    ax.text(.748,.172,'Accepted nominal geometry path',ha='center',weight='bold',fontsize=7.6)
    arrow(ax,(.748,.131),(.748,.099),GREEN)
    ax.text(.748,.066,'Isaac Sim replay and measured TCP',ha='center',fontsize=8,weight='bold')
    ax.text(.265,.066,'Retries within budget; unresolved runs recorded',ha='center',fontsize=7.1,color=GRAY)
    return fig


def stick(ax, q, model, color, basis):
    frames = model.transforms(q.astype(float))[0]
    joints = ['robot_base'] + [f'link_{i}' for i in range(1,7)] + ['flange']
    p = np.array([frames[n][:3,3] for n in joints]) @ basis.T
    ax.plot(*p.T, '-o', color=color, lw=1.15, ms=2.2, mec='white', mew=.3)
    ax.plot([p[0,0]-.12,p[0,0]+.12],[p[0,1]]*2,color=GRAY,lw=.8)


def fig3():
    fig = plt.figure(figsize=dimensions(138))
    ax = fig.add_axes([.025,.71,.95,.245])
    ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax, '(a) Offline training from robot kinematics')
    lines = [('1P', ORANGE)] + [('6R', BLUE)] * 6
    for i, (label, color) in enumerate(lines):
        x = .035+i*.032
        ax.plot([x,x],[.53,.77],color='#BFCBD3')
        ax.plot(x,.55+.032*(i%4),'o',ms=4,color=color)
    ax.text(.13,.33,'Joint-limit samples q',ha='center',weight='bold')
    arrow(ax,(.265,.64),(.34,.64))
    ax.text(.43,.65,'FK',ha='center',weight='bold',color=BLUE,fontsize=12)
    ax.text(.43,.33,'Flange pose X',ha='center',weight='bold')
    arrow(ax,(.52,.64),(.60,.64))
    ax.text(.70,.65,'(q, X)',ha='center',weight='bold',color=BLUE,fontsize=12)
    ax.text(.70,.33,'Synthetic training pairs',ha='center',weight='bold')
    arrow(ax,(.775,.64),(.83,.64))
    ax.text(.91,.65,'IKFlow',ha='center',weight='bold',color=BLUE,fontsize=11)
    ax.text(.91,.33,'Condition on X',ha='center',weight='bold')
    ax.axhline(.15,color='#CBD6DE',lw=.7)
    q = data(POOL)['q']
    raw = data('results/v3/fast_r12_mesh_seed1/R12_W002/mesh_on/path.npz')
    tcp = tool_poses(raw['target'],raw['T_F_TCP'])
    eligible = data(POOL)['pose_eligible']
    candidates = np.flatnonzero(eligible.all(1))
    chosen = [int(candidates[0])]
    poses = q[:,len(tcp)//2]
    for _ in range(2):
        separation = np.linalg.norm(poses[candidates,None]-poses[chosen],axis=2).min(axis=1)
        chosen.append(int(candidates[separation.argmax()]))
    selected = chosen
    assert len(selected)==3
    ks = [0, len(tcp)//2, len(tcp)-1]
    model = SerialRobot(frozen.source('assets/assumption_robot/robot.urdf'))
    basis = np.array([[.82,.57,0],[-.14,.20,.969]])
    chain = [(q[i,k], color) for i,color in zip(selected,[BLUE,GREEN,ORANGE]) for k in ks]
    cloud = np.vstack([np.array([v[:3,3] for v in model.transforms(row.astype(float))[0].values()]) @ basis.T
                       for row,_ in chain])
    title = fig.add_axes([.025,.08,.54,.62]); title.axis('off')
    panel_title(title,'(b) Same reference, different latent sequences')
    for r,(i,color) in enumerate(zip(selected,[BLUE,GREEN,ORANGE])):
        fig.text(.03,.488-r*.135,f'z{r+1}',color=color,fontsize=8.5)
        for c,k in enumerate(ks):
            ax = fig.add_axes([.075+c*.154,.45-r*.135,.145,.12])
            stick(ax,q[i,k],model,color,basis)
            ax.set(xlim=(cloud[:,0].min()-.16,cloud[:,0].max()+.16),
                   ylim=(cloud[:,1].min()-.08,cloud[:,1].max()+.08),aspect='equal')
            ax.axis('off')
            if r == 0: ax.set_title(f'Node {k+1}',fontsize=7.3,pad=0)
    fig.text(.04,.105,'R12_W002 · three saved refined candidate rows',fontsize=7.4)
    ref_ax = fig.add_axes([.263,.035,.27,.06]); ref_ax.axis('off')
    ref_xy = tcp[:,:3] @ basis.T
    ref_ax.plot(*ref_xy.T, color=GRAY, lw=.9)
    ref_ax.plot(*ref_xy[ks].T, 'o', ms=3, color=GRAY)
    fig.text(.04,.058,'Shared TCP reference',fontsize=7.2,color=GRAY)
    ax = fig.add_axes([.59,.08,.38,.62]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(c) Layered graph and DP')
    graph(ax,.15,.335,.80,.43,[2,2,1,0,0],True)
    ax.text(.56,.065,'Illustrated minimum-cost connection',ha='center',fontsize=7.1)
    CHECKS['fig3'] = dict(task='R12_W002', candidate_rows_0based=selected,
                          displayed_nodes_1based=[k+1 for k in ks], dp_panel='mechanism schematic')
    return fig


def fig4():
    fig = plt.figure(figsize=dimensions(139))
    gs = fig.add_gridspec(2, 2, height_ratios=[1,.73], left=.05, right=.96,
                          top=.92, bottom=.07, hspace=.31, wspace=.14)
    ax = fig.add_subplot(gs[0,0]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(a) Flange rotation shifts the TCP')
    tip, tilted, flange = (.86,.39),(.85,.67),(.10,.39)
    ax.plot([flange[0],tip[0]], [flange[1],tip[1]], color=BLUE,lw=2)
    ax.plot([flange[0],tilted[0]], [flange[1],tilted[1]], color=ORANGE,lw=1.5,ls='--')
    ax.plot(*flange,'o',color=INK,ms=4)
    ax.plot(*tip,'o',color=BLUE,ms=4); ax.plot(*tilted,'o',color=ORANGE,ms=4)
    arrow(ax,(.28,.39),(.28,.457),ORANGE,style='<->')
    ax.text(.31,.49,'0.1°',color=ORANGE,fontsize=9)
    arrow(ax,(.10,.25),(.86,.25),BLUE,style='<->')
    ax.text(.48,.155,'590 mm nominal offset',ha='center',color=BLUE,weight='bold')
    arrow(ax,(.93,.39),(.93,.67),ORANGE,style='<->')
    ax.text(.89,.75,'≈ 1.03 mm',ha='right',color=ORANGE,weight='bold')
    ax.text(.07,.70,'Flange pivot',fontsize=8)
    ax.text(.10,.028,'Transverse rotation; angle exaggerated.',fontsize=7.2,color=GRAY)
    ax = fig.add_subplot(gs[0,1]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(b) Scale mixed joint updates')
    xs = np.linspace(.11,.92,7)
    for i,x in enumerate(xs):
        c = ORANGE if i == 0 else BLUE
        ax.add_patch(Rectangle((x-.052,.61),.104,.15,fc=c,ec='none',alpha=.90))
        ax.text(x,.685,f'J{i}',ha='center',va='center',color='white',weight='bold')
        ax.text(x,.505,'0.2' if i == 0 else '1',ha='center',color=c,fontsize=9,weight='bold')
    ax.text(.5,.845,r'Scale the Jacobian $J_s=JS$; map back $\Delta q=S\Delta u$',ha='center',fontsize=7.6)
    ax.text(.1,.335,'Linear axis',ha='left',color=ORANGE,weight='bold')
    ax.text(.92,.335,'Six rotary joints',ha='right',color=BLUE,weight='bold')
    ax.text(.1,.235,'0.06 m',ha='left',fontsize=12,color=ORANGE)
    ax.text(.92,.235,'0.3 rad each',ha='right',fontsize=12,color=BLUE)
    ax.text(.5,.065,'Scale the full step by the largest cap ratio if it exceeds 1.',ha='center',fontsize=7.2)
    ax = fig.add_subplot(gs[1,:]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(c) Test six fractions of the bounded step at each node')
    ax.text(.065,.66,r'$q_i$',ha='center',va='center',fontsize=12,color=BLUE)
    xs = np.linspace(.21,.77,6)
    for x,label in zip(xs,['1','1/2','1/4','1/8','1/16','1/32']):
        ax.add_patch(FancyBboxPatch((x-.04,.55),.08,.22,boxstyle='round,pad=.009',fc=PALE,ec='#B9CCD9',lw=.65))
        ax.text(x,.66,label,ha='center',va='center',color=BLUE,weight='bold')
    arrow(ax,(.102,.66),(.159,.66),BLUE)
    arrow(ax,(.82,.66),(.885,.66),BLUE)
    ax.text(.936,.66,r'$q_i^{+}$',ha='center',va='center',fontsize=12,color=BLUE)
    ax.text(.5,.39,'Joint-limit clamp → FK → weighted TCP residual',ha='center',weight='bold')
    ax.text(.5,.16,'Choose the lowest finite cost that improves the current state; otherwise retain it.',ha='center',fontsize=7.7)
    CHECKS['fig4_transverse_mm'] = float(590*np.sin(np.deg2rad(.1)))
    return fig


def fig5():
    fig = plt.figure(figsize=dimensions(178))
    gs = fig.add_gridspec(3, 2, height_ratios=[1,1,1.07], left=.10, right=.975,
                          top=.90, bottom=.075, hspace=.55, wspace=.37)
    pool = data(POOL)
    mask = data(REPAIR/'clearance_mask.npz')
    base_mask = pool['pose_eligible'] & ~pool['environment_collision'] & ~pool['self_collision']
    tight_mask = mask['eligible'] & ~mask['forbidden']
    assert base_mask.shape == tight_mask.shape and np.all(base_mask | ~tight_mask)
    classes = ListedColormap(['#E9EEF2',ORANGE,GREEN])
    handles = [Line2D([0],[0],ls='None',marker='s',color=c,label=t,markersize=5)
               for c,t in [('#E9EEF2','Pose ineligible'),(ORANGE,'Geometry excluded'),(GREEN,'Eligible')]]
    fig.legend(handles=handles,ncol=3,loc='upper center',bbox_to_anchor=(.52,.984),frameon=False)
    for c,(values,label) in enumerate([(base_mask,'Original mesh mask'),(tight_mask,'20 mm source + LOD mask')]):
        ax = fig.add_subplot(gs[0,c])
        ax.imshow(np.where(pool['pose_eligible'],np.where(values,2,1),0),vmin=0,vmax=2,aspect='auto',cmap=classes)
        label = f'{label} · {values.sum()}/{values.size}'
        panel_title(ax, ('(a) ' if c == 0 else '') + label)
        ax.set(xticks=[0,5,11],xticklabels=[1,6,12],yticks=[0,31,63],yticklabels=[1,32,64],
               xlabel='Reference node',ylabel='Candidate row' if c == 0 else '')
    CHECKS['fig5_eligible_nodes'] = dict(original=int(base_mask.sum()), margin20=int(tight_mask.sum()), pool_nodes=base_mask.size)
    old = data('results/v3/fast_r12_mesh_seed1/R12_W002/mesh_on/path.npz')
    new = data(REPAIR/'path.npz')
    assert np.array_equal(old['target'],new['target'])
    assert np.array_equal(old['T_F_TCP'],new['T_F_TCP'])
    tcp = tool_poses(new['target'],new['T_F_TCP'])
    pos = tcp[:,:3] - tcp[:1,:3]
    basis = np.linalg.svd(pos-pos.mean(0), full_matrices=False)[2][:2]
    uv = pos @ basis.T * 1000
    ax = fig.add_subplot(gs[1,0])
    ax.plot(*uv.T,'-o',ms=2.7,color=GRAY)
    panel_title(ax,'(b) One shared TCP reference')
    ax.set(xlabel='Projected u (mm)',ylabel='v (mm)',ylim=(-5,5),yticks=[-5,0,5])
    ax.grid(alpha=.18)
    ax = fig.add_subplot(gs[1,1])
    x = np.arange(1,len(tcp)+1)
    ax.plot(x,old['q'][:,0],'-o',color=ORANGE,ms=2.5,label='Original')
    ax.plot(x,new['q'][:,0],'-s',color=GREEN,ms=2.5,label='Reselected')
    panel_title(ax,'R12_W002 · different joint paths')
    ax.set(xlabel='Reference node',ylabel='Linear-axis position (m)')
    ax.legend(loc='center right',frameon=False)
    ax.grid(alpha=.18)
    ax = fig.add_subplot(gs[2,0]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(c) Linear-joint interval verification')
    ax.text(.03,.86,r'Midpoint $q_m$ and pair reach bound $B$',fontsize=8.0,weight='bold')
    ax.text(.06,.62,r'$d(q_m)>\delta+B+\epsilon$',color=GREEN,fontsize=8.3)
    ax.text(.66,.62,'Accept',color=GREEN,fontsize=8.2,weight='bold')
    ax.text(.06,.42,r'$d(q_m)\leq\delta+\epsilon$',color=RED,fontsize=8.3)
    ax.text(.66,.42,'Reject',color=RED,fontsize=8.2,weight='bold')
    ax.text(.06,.22,'Otherwise',color=BLUE,fontsize=8.3)
    ax.text(.66,.22,'Bisect',color=BLUE,fontsize=8.2,weight='bold')
    ax.text(.03,.025,'Require both halves to pass. Check all pairs.',fontsize=7.3,color=GRAY)
    for y,c in [(.65,GREEN),(.45,RED),(.25,BLUE)]: arrow(ax,(.49,y),(.61,y),c)
    control = data('results/v42/controls/crossing/queries.npz')
    ix = np.argsort(control['q'][:,0])
    values = control['distance_m'][ix,0]*1000
    assert np.allclose(values,[900.,0.,900.]) and control['intersection'][ix,0].tolist()==[False,True,False]
    ax = fig.add_subplot(gs[2,1])
    x = (control['q'][ix,0]+1)/2
    ax.scatter(x[[0,2]],values[[0,2]],s=21,color=GREEN,zorder=4,label='Clear endpoints')
    ax.scatter(x[1],values[1],s=34,marker='x',color=RED,zorder=4,label='Midpoint collision')
    ax.vlines(x,0,values,colors='#B8C7CA',lw=.65)
    ax.set(xlim=(-.09,1.09),ylim=(-65,1020),xticks=[0,.5,1],xlabel='Interval fraction',ylabel='Queried gap (mm)')
    panel_title(ax,'Saved thin-obstacle control')
    ax.legend(loc='center',frameon=False,fontsize=7.0)
    return fig


def fig6():
    fig, axes = plt.subplots(1,3,figsize=dimensions(79),gridspec_kw={'width_ratios':[1,1,1.08]})
    rows = frozen.rows('results/aggregate/v3/task_metrics.csv')
    for ax,horizon,letter in zip(axes[:2],[5,50],'ab'):
        for cohort,color,method,ls in [
            ('fast_all162_cpp_seed1',BLUE,'Generative kinematic','-'),
            ('fast_all162_numeric_seed1',ORANGE,'Numerical continuous IK','--')]:
            cohort_rows = [r for r in rows if r['cohort']==cohort]
            assert len(cohort_rows)==162
            diagrams.fp.budgets(ax,cohort_rows,color,method,ls,horizon)
        ax.axvline(2.5,color=GRAY,ls=':',lw=.65)
        panel_title(ax,f'({letter}) 0–{horizon} s budget')
    axes[0].set_ylabel('Cumulative success (%)')
    axes[1].tick_params(labelleft=False)
    axes[0].text(2.6,76,'87.04%',color=BLUE,fontsize=7.2)
    axes[0].text(2.6,4,'9.26%',color=ORANGE,fontsize=7.2)
    rows = frozen.rows('results/aggregate/v4/v3_paired_first_solution.csv')
    numeric = np.array([float(r['numeric_seconds']) for r in rows])
    generated = np.array([float(r['cppflow_seconds']) for r in rows])
    assert len(rows)==152 and np.all(numeric>0) and np.all(generated>0)
    faster,ratio = int(np.sum(numeric>generated)),float(np.median(numeric/generated))
    assert faster==144 and round(ratio,2)==6.86
    ax = axes[2]
    lim = [min(numeric.min(),generated.min())*.78,max(numeric.max(),generated.max())*1.22]
    ax.plot(lim,lim,ls=':',lw=.85,color=GRAY)
    ax.scatter(numeric,generated,s=7,c=np.where(generated<numeric,BLUE,ORANGE),alpha=.63,edgecolors='none')
    ax.set(xscale='log',yscale='log',xlim=lim,ylim=lim,xlabel='Numerical IK (s)',ylabel='Generative (s)')
    panel_title(ax,'(c) 152 paired tasks')
    ax.text(.04,.96,f'{faster}/152 faster\nMedian ratio {ratio:.2f}×',transform=ax.transAxes,va='top',
            fontsize=7.0,bbox=dict(fc='white',ec='none',alpha=.95,pad=1))
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.49,.987))
    fig.subplots_adjust(left=.085,right=.98,bottom=.195,top=.78,wspace=.39)
    CHECKS['fig6'] = dict(common=152, generative_faster=faster, median_paired_numeric_over_gen=ratio)
    return fig


def fig7():
    rows = frozen.rows('results/aggregate/v4/kinematic_tasks.csv')
    budgets = [1,2.5,5,10,50]
    groups = []
    for method in frozen.METHODS:
        cohort = [r for r in rows if r['method']==method]
        assert len(cohort)==48
        groups.append(np.array([sum(frozen.good(r) and float(r['first_valid_seconds'])<=t for r in cohort) for t in budgets]))
    assert [g[1] for g in groups]==[37,36,46]
    fig,ax = plt.subplots(figsize=dimensions(80))
    x = np.arange(len(budgets)); width = .23
    ax.axvspan(.60,1.40,color=PALE,zorder=0)
    for i,(group,label,color) in enumerate(zip(groups,METHOD_LABELS,METHOD_COLORS)):
        bars = ax.bar(x+(i-1)*width, group/48*100, width, color=color,label=label,zorder=2)
        ax.bar_label(bars,labels=[str(v) for v in group],fontsize=7,padding=2)
    ax.text(1,108,'+18.75 percentage points',ha='center',color=BLUE,weight='bold',fontsize=8.1)
    ax.set(ylim=(0,119),yticks=[0,25,50,75,100],xticks=x,xticklabels=[str(t) for t in budgets],
           xlabel='Computation budget (s)',ylabel='Cumulative success (%)')
    ax.grid(axis='y',alpha=.19,zorder=0)
    fig.legend(*ax.get_legend_handles_labels(),loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.54,.992))
    fig.subplots_adjust(left=.103,right=.98,top=.85,bottom=.18)
    CHECKS['fig7'] = dict(budgets_s=budgets, counts=[g.tolist() for g in groups], total_per_method=48)
    return fig


def fig8():
    fig = capture(frozen,'save',frozen.trace)
    first = [x['first_valid_s'] for x in frozen.CHECKS['W004_short_budget'] if x['first_valid_s'] is not None]
    assert len(first)==1 and round(first[0],3)==1.276
    for ax in fig.axes:
        for txt in list(ax.texts):
            if txt.get_text().startswith('First valid'):
                txt.remove()
        ax.axvline(first[0],color=BLUE,lw=.8,ls=(0,(3,2)),alpha=.9)
        ax.annotate('1.276 s',xy=(first[0],.96),xycoords=ax.get_xaxis_transform(),
                    xytext=(4,0),textcoords='offset points',va='top',color=BLUE,fontsize=7.2,
                    bbox=dict(fc='white',ec='none',alpha=.9,pad=1))
    fig.legends[0].remove()
    handles = [Line2D([0],[0],color=c,ls=s,lw=1.2,label=l) for c,s,l in zip(METHOD_COLORS,METHOD_LINES,METHOD_LABELS)]
    fig.legend(handles=handles,loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.53,1))
    fig.text(.51,.034,'Open circles mark the same first accepted path in all three metrics.',
             ha='center',fontsize=7.1,color=GRAY)
    fig.subplots_adjust(bottom=.23,top=.81,wspace=.46)
    CHECKS['fig8'] = frozen.CHECKS['W004_short_budget']
    return fig


def fig9():
    sensitivity = frozen.rows('results/aggregate/v42/clearance_sensitivity.csv')
    repairs = frozen.rows('results/aggregate/v42/necessary_repairs.csv')
    selection = frozen.rows('results/aggregate/v42/final_selection.csv')
    flow = [r for r in selection if r['method']=='flow']
    assert len(flow)==33 and sum(r['final_20mm_accepted']=='True' for r in flow)==31 and len(repairs)==4
    fig = plt.figure(figsize=dimensions(141))
    gs = fig.add_gridspec(2,2,left=.105,right=.968,bottom=.15,top=.89,hspace=.63,wspace=.38)
    ax = fig.add_subplot(gs[0,0])
    for method,color,label,marker in [('flow',BLUE,'Generative saved','o'),('numeric',ORANGE,'Numerical saved','s')]:
        rows = [r for r in sensitivity if r['method']==method]
        ax.plot([float(r['nominal_margin_mm']) for r in rows],[int(r['accepted']) for r in rows],
                color=color,label=label,marker=marker,ms=4,mfc='white' if method=='numeric' else color)
    ax.plot(20,31,marker='*',ms=9,color=GREEN,mec='white',mew=.55,zorder=5)
    ax.annotate('4 reselected',(20,30.6),(18.9,29.3),ha='right',fontsize=7.6,color=GREEN,
                arrowprops=dict(arrowstyle='->',color=GREEN,lw=.8))
    ax.text(19.8,26.45,'27 reused',ha='right',va='top',color=BLUE,fontsize=7.8)
    ax.text(18,31.55,'31 accepted',ha='right',color=GREEN,fontsize=7.5)
    panel_title(ax,'(a) Geometry sensitivity')
    ax.set(xlim=(-1.2,22),ylim=(24.4,33),xticks=[0,5,10,20],yticks=[25,27,29,31,33],
           xlabel='Nominal environment gap (mm)',ylabel='Accepted paths / 33')
    ax.grid(alpha=.18); ax.legend(loc='lower left',frameon=False,fontsize=7.0)
    ax = fig.add_subplot(gs[0,1])
    y = np.arange(len(repairs))
    tags = [r['key'].replace('flow_','') for r in repairs]
    before = np.array([float(r['old_source_min_mm']) for r in repairs])
    after = np.array([float(r['new_source_min_mm']) for r in repairs])
    lower = np.array([float(r['new_interval_lower_mm']) for r in repairs])
    assert np.all(before<20) and np.all(lower>20) and np.all(lower<after)
    for pos,a,b in zip(y,before,after): ax.plot([a,b],[pos,pos],color='#C8D4DB',zorder=0)
    ax.scatter(before,y,marker='o',s=17,c=ORANGE,label='Original sampled minimum',zorder=4)
    ax.scatter(after,y,marker='s',s=20,c=BLUE,label='Reselected sampled minimum',zorder=4)
    ax.scatter(lower,y,marker='D',s=22,edgecolor=GREEN,facecolor='white',label='Interval lower bound',zorder=5)
    ax.axvline(20,color=GRAY,ls=':',lw=.8)
    ax.set(xlim=(0,310),ylim=(3.55,-.55),yticks=y,yticklabels=tags,xlabel='Source surface distance (mm)')
    ax.tick_params(axis='y',labelsize=6.8); ax.grid(axis='x',alpha=.16)
    panel_title(ax,'(b) Source gaps of four repairs')
    ax.legend(loc='upper right',bbox_to_anchor=(1.02,-.29),frameon=False,fontsize=6.8,ncol=1)
    ax = fig.add_subplot(gs[1,:])
    runtime = np.array([float(r['incremental_seconds']) for r in repairs])
    bars = ax.bar(y,runtime,.51,color=GREEN)
    ax.bar_label(bars,fmt='%.2f s',padding=3,fontsize=7.8)
    panel_title(ax,'(c) Added computation for each reselection')
    ax.set(xticks=y,xticklabels=tags,ylabel='Incremental time (s)',ylim=(0,9.1))
    ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
    fig.text(.055,.041,'Original and reselected minima are sampled values. Diamonds are conservative interval bounds.',
             fontsize=7.4)
    fig.text(.055,.017,'Times use the existing pool and include screening, reselection and the planner’s interval check.',
             fontsize=7.4,color=GRAY)
    CHECKS['fig9'] = dict(reused=27,reselected=4,accepted=31,incremental_seconds=dict(zip(tags,runtime.tolist())))
    return fig


def nearest_line(ax, uv):
    ax.plot(*uv.T,color='white',lw=2.8,zorder=6)
    ax.plot(*uv.T,color=ORANGE,lw=1.1,ls=(0,(3,1)),zorder=7)
    for point,color in zip(uv,[BLUE,ORANGE]):
        ax.plot(*point,'o',ms=3.7,color=color,mec='white',mew=.65,zorder=8)


def fig10():
    directory = V42/'render_compare'
    frames = frozen.frames(directory)
    point_data = frozen.read(PRIVATE/'nearest_points.json')
    assert point_data['render_manifest_sha256']==sha(directory/'render_manifest.json')
    witness = point_data['witnesses']
    fig = plt.figure(figsize=dimensions(187))
    gs = fig.add_gridspec(2,2,left=.025,right=.975,bottom=.105,top=.91,hspace=.36,wspace=.065)
    model = SerialRobot(frozen.source('assets/assumption_robot/robot.urdf'))
    for r,task in enumerate(['R12_W002','R22_W024']):
        pair = [frames[task+'_'+v] for v in ['V41','V42']]
        for attr in ['camera_eye','camera_center','sample_index']:
            assert pair[0][attr]==pair[1][attr]
        paths = [data(f['source_npz']) for f in pair]
        for field in ['target','T_F_TCP','T_C_B0','T_C_O']:
            assert np.array_equal(paths[0][field],paths[1][field])
        zoom_width = 410
        for c,(f,d) in enumerate(zip(pair,paths)):
            q = d['q'][f['sample_index']]
            record = witness[f['key']]
            assert hashlib.sha256(q.tobytes()).hexdigest()==record['q_sha256']==f['q_sha256']
            assert sha(ROOT/f['source_npz'])==record['source_npz_sha256']
            points = np.asarray(record['points_B0_m'])
            assert np.isclose(np.linalg.norm(points[1]-points[0])*1000,record['distance_mm'],atol=1e-6)
            uv = projection(points,f)
            center = uv.mean(0)
            dx,dy = zoom_width/2,zoom_width/3
            x0,y0 = np.clip(center-[dx,dy],[0,0],[1800-2*dx,1200-2*dy])
            sub = gs[r,c].subgridspec(2,1,height_ratios=[1,.48],hspace=.10)
            ax = fig.add_subplot(sub[0])
            title = f'({chr(97+2*r+c)}) {task} · '+('original' if c==0 else 'reselected')
            frame_image(ax,directory,f,title)
            tcp = tool_poses(d['target'][[f['sample_index']]],d['T_F_TCP'])[0]
            cp = projection(tcp[:3],f)[0]
            ax.plot(*cp,'*',ms=9.5,color=PURPLE,mec='white',mew=.85,zorder=9)
            base = model.transforms(q.astype(float))[0]['robot_base'][:3,3] - [0,0,.16]
            slide = projection([base-[.22,0,0],base+[.22,0,0]],f)
            arrow(ax,slide[0],slide[1],BLUE,style='<->')
            ax.text(.02,.025,f'J0 = {q[0]:.3f} m',transform=ax.transAxes,color=BLUE,fontsize=7.2,
                    bbox=dict(fc='white',ec='none',pad=1))
            ax.add_patch(Rectangle((x0,y0),2*dx,2*dy,fc='none',ec=ORANGE,linewidth=.9,zorder=8))
            ax = fig.add_subplot(sub[1])
            frame_image(ax,directory,f)
            ax.set(xlim=(x0,x0+2*dx),ylim=(y0+2*dy,y0))
            nearest_line(ax,uv)
            ax.text(1.05,.48,f"{record['distance_mm']:.2f}\nmm",transform=ax.transAxes,
                    va='center',color=ORANGE,fontsize=8.2,weight='bold')
    handles = [Line2D([0],[0],marker='*',ls='None',color=PURPLE,label='Shared TCP target',ms=8),
               Line2D([0],[0],color=BLUE,ls='-',label='J0 direction'),
               Line2D([0],[0],color=ORANGE,ls='--',label='Projected nearest pair')]
    fig.legend(handles=handles,ncol=3,loc='upper center',bbox_to_anchor=(.5,.988),frameon=False)
    fig.text(.032,.047,'Same reference node and camera per row. Crops use a common image scale.',fontsize=7.4)
    fig.text(.032,.025,'Closest points are computed on source meshes; opaque car rendering uses visual LOD.',fontsize=7.3,color=GRAY)
    return fig


def simulation():
    curves = []
    for row in frozen.rows('results/aggregate/v42/simulation_results.csv'):
        key = row['key']
        path = V42/'validation'/key
        source_path = path/'dense/reference.npz'
        measurement_path = path/'isaac/measurements.npz'
        ref, measured = data(source_path), data(measurement_path)
        assert sha(source_path)==row['reference_sha256'] and sha(measurement_path)==row['measurement_sha256']
        assert np.array_equal(ref['q'],measured['q']) and np.array_equal(ref['poses'],measured['reference'])
        target = ref['nominal_tcp_target']
        actual = tool_poses(measured['actual'],ref['T_F_TCP'])
        pos = np.linalg.norm(actual[:,:3]-target[:,:3],axis=1)*1000
        rot = np.rad2deg(angular_distance(actual[:,3:],target[:,3:]))
        assert len(pos)==int(row['dense_states'])
        assert np.isclose(pos.max(),float(row['tcp_position_max_mm']),atol=1e-10,rtol=0)
        assert np.isclose(rot.max(),float(row['tcp_rotation_max_deg']),atol=1e-10,rtol=0)
        curves.append(dict(task=key.replace('flow_',''),target=target,measured=actual,pos=pos,rot=rot))
    assert sum(len(c['pos']) for c in curves)==238
    return curves


def fig11():
    curves = simulation()
    r22 = next(c for c in curves if c['task']=='R22_W024')
    directory = OLD/'render_a'; frames = frozen.frames(directory)
    selected = [frames['R22_W024_'+s] for s in ['start','middle','end']]
    assert all(f['camera_eye']==selected[0]['camera_eye'] for f in selected)
    for frame in selected: frozen.check_frame(frame,directory)
    fig = plt.figure(figsize=dimensions(173))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.25,.91,.90], left=.095,right=.97,top=.945,
                          bottom=.15,hspace=.42)
    scene = gs[0].subgridspec(1,2,width_ratios=[1.85,1],wspace=.05)
    ax = fig.add_subplot(scene[0])
    f = selected[1]
    frame_image(ax,directory,f,'(a) R22_W024 · Isaac Sim scene')
    uv = projection(r22['target'][:,:3],f)
    ax.plot(*uv.T,color=PURPLE,lw=1.2,zorder=5)
    ax.text(.02,.025,'TCP reference projection',transform=ax.transAxes,fontsize=7.2,color=PURPLE,
            bbox=dict(fc='white',ec='none',pad=1.4))
    ax = fig.add_subplot(scene[1]); ax.axis('off')
    ax.text(.04,.77,'R22_W024',weight='bold',fontsize=11,color=BLUE)
    ax.text(.04,.61,'V4.2 reselected path',fontsize=8.2)
    ax.text(.04,.48,'144 saved command states',fontsize=8.2)
    ax.text(.04,.29,'Isaac Sim kinematic playback',fontsize=8.0,color=GRAY)
    ax.text(.04,.17,'Measured flange → nominal TCP',fontsize=7.7,color=GRAY)
    seq = gs[1].subgridspec(1,3,wspace=.045)
    for c,f in enumerate(selected):
        ax = fig.add_subplot(seq[c])
        frame_image(ax,directory,f,('(b) ' if c==0 else '')+f'{["Start","Middle","End"][c]} · {f["sample_index"]+1}/144')
    plots = gs[2].subgridspec(1,3,wspace=.50)
    ax = fig.add_subplot(plots[0])
    origin = r22['target'][0,:3]
    relative = r22['target'][:,:3] - origin
    basis = np.linalg.svd(relative-relative.mean(0),full_matrices=False)[2][:2]
    for value,label,color,ls in [('target','Reference TCP',GRAY,'-'),('measured','Isaac TCP',BLUE,'--')]:
        xy = planar(r22[value][:,:3],origin,basis)
        ax.plot(*xy.T,ls=ls,color=color,label=label,lw=1.25)
    for f in selected:
        i = f['sample_index'];xy = planar(r22['target'][i,:3],origin,basis)
        ax.plot(*xy,'o',ms=3,color=BLUE)
    panel_title(ax,'(c) Reference / measured TCP')
    ax.set(xlabel='Projected u (mm)',ylabel='v (mm)')
    ax.legend(frameon=False,fontsize=6.9)
    ax.grid(alpha=.18)
    for j,(key,label,title) in enumerate([('pos','Position error (mm)','(d) TCP position error'),
                                       ('rot','Orientation error (deg)','(e) TCP orientation error')]):
        ax = fig.add_subplot(plots[j+1])
        for row,color,ls in zip(curves,SIM_COLORS,['--',':','-.','-']):
            y = row[key]
            ax.plot(np.arange(len(y))/(len(y)-1),y,color=color,ls=ls,lw=1.05,label=row['task'])
        ax.ticklabel_format(style='sci',axis='y',scilimits=(0,0))
        panel_title(ax,title)
        ax.set(xlim=(0,1),ylim=(0,None),xlabel='Normalized index',ylabel=label)
        ax.grid(alpha=.17)
    fig.legend(*ax.get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.52,.046),ncol=4,frameon=False)
    fig.text(.52,.019,'Four repaired paths · 238 measured states · 0.1 mm / 0.1° acceptance limits',ha='center',fontsize=7.2)
    CHECKS['fig11'] = {r['task']:dict(nodes=len(r['pos']),max_mm=float(r['pos'].max()),max_deg=float(r['rot'].max())) for r in curves}
    return fig


def main(output):
    output.mkdir(parents=True,exist_ok=True)
    review = output/'review'; review.mkdir(exist_ok=True)
    for src in ['src/industrial_cppflow/stable_lm.py','src/industrial_cppflow/clearance_scene.py',
                'scripts/v42_audit.py','scripts/v42_controls.py','scripts/v4_collision_plan.py',
                'scripts/paper_submission_8fig.py','scripts/v42_render_comparison.py',
                'scripts/paper_ori2_nearest.py','scripts/paper_ori2_figures.py']:
        frozen.source(src)
    files = {}
    pdfs = []
    for i,(fn,stem) in enumerate(zip([fig1,fig2,fig3,fig4,fig5,fig6,fig7,fig8,fig9,fig10,fig11],STEMS),1):
        name = f'Fig{i:02d}_{stem}'
        fig = fn()
        for ext in ['pdf','svg','png']:
            p = output/f'{name}.{ext}'
            fig.savefig(p,dpi=600)
            files[p.name] = sha(p)
        plt.close(fig)
        p = output/f'{name}.pdf'; pdfs.append(p)
        subprocess.run(['pdftoppm','-scale-to','1400','-singlefile','-png',str(p),
                        str(review/f'Fig{i:02d}')],check=True)
        print(name,flush=True)
    combined = output/'FIGURES_01_11.pdf'
    temporary = output/'combined.tmp.pdf'
    subprocess.run(['pdfunite',*map(str,pdfs),str(temporary)],check=True)
    temporary.replace(combined)
    files[combined.name] = sha(combined)
    assert 'Pages:           11' in subprocess.check_output(['pdfinfo',str(combined)],text=True)
    for name in files:
        if name.endswith('.png'):
            with Image.open(output/name) as im:
                assert min(im.info['dpi'])>599
    for rel,digest in SOURCES.items():
        assert sha(ROOT/rel)==digest,rel
    record = dict(status='BUILT',files=files,sources=SOURCES,checks=CHECKS,
                  benchmark_runs=0,training_runs=0,planning_runs=0,physics_replays=0)
    (output/'figure_manifest.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=PRIVATE/'figures')
    main(parser.parse_args().output)
