"""Build the eleven ori2 paper figures using frozen industrial evidence."""
import argparse
import hashlib
import json
import shutil
import subprocess
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.colors import ListedColormap, to_rgb
from matplotlib import patheffects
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
FROZEN_EXPORT = PRIVATE / 'figures'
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
    fig.set_size_inches(*dimensions(144))
    for t in list(fig.texts):
        t.remove()
    robot_ax, oblique, top = fig.axes
    robot_ax.set_position([.024, .080, .456, .389])
    oblique.set_position([.025, .546, .465, .363])
    top.set_position([.52, .546, .456, .363])
    panel_title(oblique, '(a) Assigned TCP reference paths')
    panel_title(top, '(b) Top view · R11_W002 detail location')
    panel_title(robot_ax, '(c) ABB 6R with nominal linear axis')
    for annotation in robot_ax.texts:
        if annotation.get_text().startswith('J0:'):
            annotation.set_fontsize(7.1)
            annotation.set_position((10, -9))
    kin = frozen.frames(OLD/'reused_frames/original')['R11_W002_kinematics']
    saved = data(kin['source_npz'])
    robot = SerialRobot(frozen.source('assets/assumption_robot/robot.urdf'))
    flange = robot.transforms(saved['q'][kin['sample_index']])[0]['flange']
    tcp_frame = flange @ saved['T_F_TCP']
    assert np.isclose(np.linalg.norm(tcp_frame[:3,3]-flange[:3,3]), .59)
    endpoints = projection([flange[:3,3],tcp_frame[:3,3]],kin)
    offset = np.array([-155., 12.])
    dim = endpoints + offset
    for p, d in zip(endpoints, dim):
        robot_ax.plot(*np.vstack([p,d]).T, color=INK, ls=':', lw=.65, zorder=8)
    arrow(robot_ax,dim[0],dim[1],INK,style='<->')
    robot_ax.annotate('590 mm nominal',dim.mean(0),xytext=(.035,.15),
                      textcoords='axes fraction',ha='left',va='center',fontsize=7.0,
                      arrowprops=dict(arrowstyle='-',color=INK,lw=.55),
                      bbox=dict(fc='white',ec='none',alpha=.94,pad=1), zorder=9)
    ref = data('data/processed/tasks/R11_W002/path.npz')
    original = ref['raw_poses']
    mapping = ref['original_sample_indices']
    dense = ref['poses']
    assert np.allclose(dense[mapping, :3], original[:, :3])
    i, j = 2, 6
    sl = slice(mapping[i], mapping[j]+1)
    curves, assignment = frozen.load_assigned_references()
    common_path = next(c['xyz'] for c in curves if c['task_id']=='R11_W002')
    transform = np.asarray(assignment['T_C_O'])
    assert np.allclose(common_path,dense[:,:3]@transform[:3,:3].T+transform[:3,3])
    views = frozen.frames(SCENE)
    for axis, view, location in [(oblique,'oblique',(.055,.82)),(top,'top',(.06,.85))]:
        selected = projection(common_path[sl],views[view])
        axis.plot(*selected.T, color=ORANGE, lw=2.0, zorder=9,
                  path_effects=[patheffects.withStroke(linewidth=3.2,foreground='white')])
        axis.annotate('R11_W002 → (d)', selected[len(selected)//2], xytext=location,
                      textcoords='axes fraction', color=INK, fontsize=7.2, zorder=11,
                      bbox=dict(fc='white',ec=ORANGE,lw=.65,pad=1.7),
                      arrowprops=dict(arrowstyle='->',color=ORANGE,lw=.85))
    p = dense[sl, :3]
    origin = p[0]
    # Fit the view to the actual local segment. Its on-page axes remain metric.
    basis = np.linalg.svd(p - p.mean(0), full_matrices=False)[2][:2]
    if planar(p, origin, basis)[-1, 0] < 0:
        basis[0] *= -1
    ax = fig.add_axes([.568, .145, .40, .325])
    xy = planar(p, origin, basis)
    ax.plot(*xy.T, color=BLUE, lw=1.2)
    ax.scatter(*xy.T, s=6, c=BLUE, label='Interpolated', zorder=3)
    raw = planar(original[i:j+1, :3], origin, basis)
    ax.scatter(*raw.T, s=33, facecolors='white', edgecolors=ORANGE, linewidths=1.2,
               label='RAPID target', zorder=5)
    length = np.ptp(xy[:, 0]) * .085
    for k in [0, len(p)//2, len(p)-1]:
        R = Rotation.from_quat(np.roll(dense[sl][k, 3:], -1)).as_matrix()
        uv = basis @ R * length
        for comp, col in zip(uv.T, [RED, GREEN, PURPLE]):
            arrow(ax, xy[k], xy[k] + comp, col)
    ax.margins(x=.15, y=.36)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set(xlabel='Local u (mm)', ylabel='v (mm)')
    panel_title(ax, '(d) R11_W002 · local 2D projection')
    ax.grid(alpha=.17)
    ax.yaxis.set_major_locator(MaxNLocator(4))
    fig.legend(*ax.get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.77,.033),ncol=2,frameon=False)
    fig.text(.595,.024,'Projected TCP axes',fontsize=7)
    for x,t,col in [(.775,'x',RED),(.825,'y',GREEN),(.875,'z',PURPLE)]:
        fig.text(x,.024,'→ '+t,color=col,ha='center',fontsize=7.5)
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
    fig = plt.figure(figsize=dimensions(132))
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
    ax.text(.50,.730,'C1  Generative candidate planning',fontsize=8.0,color=BLUE,weight='bold',ha='center')
    ax.text(.50,.634,'Batch inverse sampling',ha='center')
    ax.text(.50,.600,'One latent per sequence',ha='center',color=GRAY)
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
    ax.text(.155,.293,'DP initialization',ha='center',fontsize=7.3)
    ax.text(.271,.430,'C2  Bounded-scale TCP optimization',ha='center',color=BLUE,weight='bold',fontsize=8.0)
    arrow(ax,(.235,.369),(.268,.369),BLUE)
    ax.text(.365,.383,'TCP pose correction',ha='center',fontsize=7.4)
    ax.text(.365,.317,'Path-difference update',ha='center',fontsize=7.4)
    arrow(ax,(.294,.369),(.294,.335),BLUE)
    arrow(ax,(.44,.335),(.44,.369),BLUE)
    ax.text(.265,.217,'TCP pose · joint limits · adjacent change',ha='center',fontsize=7.7)
    ax.text(.265,.172,'Accepted kinematic path',ha='center',weight='bold',fontsize=7.6)
    ax.text(.748,.426,'TCP refinement → Mesh screening + DP',ha='center',fontsize=7.6)
    arrow(ax,(.748,.410),(.748,.385),GREEN)
    ax.text(.748,.366,'Saved paths and refined candidate pool',ha='center',fontsize=7.6)
    arrow(ax,(.748,.349),(.748,.323),GREEN)
    ax.text(.748,.281,'C3  Clearance-aware reselection\nand interval verification',ha='center',
            color=GREEN,weight='bold',fontsize=8.0,linespacing=1.23)
    ax.text(.748,.218,'Reuse or reselect → Interval bounds → FCL / inclusion',ha='center',fontsize=7.2)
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


ROBOT_URDF = ROOT/'assets/assumption_robot/robot.urdf'
CAMERA_NORMAL = np.array([.28,-.94,.30])
CAMERA_NORMAL /= np.linalg.norm(CAMERA_NORMAL)
CAMERA_RIGHT = np.cross([0.,0.,1.],CAMERA_NORMAL)
CAMERA_RIGHT /= np.linalg.norm(CAMERA_RIGHT)
ROBOT_VIEW = np.stack([CAMERA_RIGHT,np.cross(CAMERA_NORMAL,CAMERA_RIGHT),CAMERA_NORMAL])


@lru_cache(maxsize=1)
def visual_meshes():
    stl_dtype = np.dtype([('normal','<f4',(3,)),('triangles','<f4',(3,3)),('attribute','<u2')])
    result = {}
    tree = ET.parse(frozen.source(ROBOT_URDF))
    for link in tree.findall('link'):
        visual = link.find('visual')
        if visual is None:
            continue
        mesh = visual.find('geometry/mesh')
        assert visual.find('origin') is None and mesh.get('scale') is None
        path = frozen.source(mesh.get('filename'))
        triangles = np.fromfile(path,dtype=stl_dtype,offset=84)['triangles']
        assert path.stat().st_size == 84+50*len(triangles)
        result[link.get('name')] = triangles.astype(float)
    assert len(result)==7
    return result


def mesh_pose(robot,q):
    frames = robot.transforms(q.astype(float))[0]
    triangles = np.concatenate([vertices@frames[link][:3,:3].T + frames[link][:3,3]
                                for link,vertices in visual_meshes().items()])
    return triangles @ ROBOT_VIEW.T, frames['robot_base'][:3,3] @ ROBOT_VIEW.T


def mesh_extent(states,targets):
    points = np.concatenate([t[:,:,:2].reshape(-1,2) for t,_ in states] + [targets[:,:2]])
    return points.min(0)-[.12,.18], points.max(0)+[.12,.10]


def draw_mesh_pose(ax, state, target, color, extent):
    triangles,base = state
    normal = np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    length = np.linalg.norm(normal,axis=1)
    # Cull rear faces and shade the actual STL faces in the same view for each q.
    visible = normal[:,2]>0
    direction = np.array([-.28,.44,.85])
    luminance = .76+.29*np.maximum((normal[visible]@direction)/length[visible],0)
    rgb = np.clip(np.array(to_rgb(color))[None,:]*luminance[:,None]+.05,0,1)
    faces = triangles[visible]
    order = np.argsort(faces[:,:,2].mean(1))
    ax.add_collection(PolyCollection(faces[order,:,:2],facecolors=rgb[order],edgecolors='face',
                                     linewidths=.14,rasterized=True))
    lower,upper = extent
    ax.set(xlim=(lower[0],upper[0]),ylim=(lower[1],upper[1]),aspect='equal')
    ax.axhline(base[1],color='#BBC6CE',lw=.55,zorder=0)
    ax.plot(*base[:2],marker='s',color=INK,mec='white',mew=.55,ms=3.2,zorder=5)
    ax.plot(*target[:2],marker='*',color=PURPLE,mec='white',mew=.50,ms=6.0,zorder=6)
    ax.axis('off')


def fig3():
    fig = plt.figure(figsize=dimensions(124))
    ax = fig.add_axes([.025,.78,.95,.175])
    ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax, '(a) Offline training from robot kinematics')
    for i, color in enumerate([ORANGE]+[BLUE]*6):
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
    selected = [17,54]
    candidates = np.flatnonzero(eligible.all(1))
    center = len(tcp)//2
    mid_slide = q[selected,center,0].mean()
    selected.append(int(candidates[np.abs(q[candidates,center,0]-mid_slide).argmin()]))
    assert len(set(selected))==3 and eligible[selected].all()
    ks = [0, len(tcp)//2, len(tcp)-1]
    model = SerialRobot(ROBOT_URDF)
    targets = tcp[ks,:3]@ROBOT_VIEW.T
    chain = [mesh_pose(model,q[i,k]) for i in selected for k in ks]
    extent = mesh_extent(chain,targets)
    title = fig.add_axes([.025,.077,.59,.655]); title.axis('off')
    panel_title(title,'(b) Saved refined candidates · R12_W002')
    for r,(i,color) in enumerate(zip(selected,[BLUE,GREEN,ORANGE])):
        fig.text(.025,.589-r*.205,f'Row {i+1}',color=color,fontsize=7.5,weight='bold')
        for c,k in enumerate(ks):
            left = .101+c*.162
            ax = fig.add_axes([left,.485-r*.205,.154,.158])
            draw_mesh_pose(ax,chain[r*len(ks)+c],targets[c],color,extent)
            if r == 0:
                fig.text(left+.077,.675,f'Target {k+1}',ha='center',fontsize=7.1)
            fig.text(left+.077,.463-r*.205,f'J0 {q[i,k,0]:.2f} m',ha='center',fontsize=6.65,color=color)
    fig.text(.035,.022,'★  Reference TCP',color=PURPLE,fontsize=7.0)
    fig.text(.193,.022,'■  Moving base',color=INK,fontsize=7.0)
    fig.text(.349,.022,'Same B0 view and scale',color=GRAY,fontsize=7.0)
    ax = fig.add_axes([.626,.095,.347,.637]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(c) Layered graph and DP')
    graph(ax,.23,.36,.72,.39,[2,2,1,0,0])
    for y,i,color in zip([.75,.555,.36],selected,[BLUE,GREEN,ORANGE]):
        ax.text(.183,y,f'Row {i+1}',ha='right',va='center',fontsize=7.2,color=color)
    for x,label in zip(np.linspace(.23,.95,5),['1','…','7','…','12']):
        ax.text(x,.245,label,ha='center',fontsize=7.3)
    ax.text(.59,.17,'Reference target index',ha='center',fontsize=7.2)
    ax.text(.55,.045,'Illustrative bottleneck-DP path',ha='center',fontsize=7.5,weight='bold')
    CHECKS['fig3'] = dict(task='R12_W002', candidate_rows_0based=selected,
                          displayed_nodes_1based=[k+1 for k in ks], dp_panel='mechanism schematic')
    return fig


def fig4():
    fig = plt.figure(figsize=dimensions(111))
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
    ax.text(.51,.375,'Per-iteration update caps',ha='center',fontsize=7.8,weight='bold')
    ax.text(.1,.265,'Linear axis',ha='left',color=ORANGE,weight='bold')
    ax.text(.92,.265,'Six rotary joints',ha='right',color=BLUE,weight='bold')
    ax.text(.1,.135,'0.06 m',ha='left',fontsize=11,color=ORANGE)
    ax.text(.92,.135,'0.3 rad each',ha='right',fontsize=11,color=BLUE)
    ax.text(.5,.01,'Scale by the largest cap ratio if it exceeds 1.',ha='center',fontsize=7.1)
    ax = fig.add_subplot(gs[1,:]); ax.set(xlim=(0,1),ylim=(0,1)); ax.axis('off')
    panel_title(ax,'(c) Test six fractions of the bounded step at each node')
    ax.text(.5,.94,r'Same current state $q_i$ and bounded direction $\Delta q_i$',ha='center',
            va='center',fontsize=8.0,weight='bold')
    xs = np.linspace(.064,.936,7)
    for x,label in zip(xs,['Current','1','1/2','1/4','1/8','1/16','1/32']):
        ax.annotate('',(x,.655),(.50,.855),arrowprops=dict(arrowstyle='->',lw=.65,color='#9CADB8'))
        ax.add_patch(FancyBboxPatch((x-.052,.49),.104,.152,boxstyle='round,pad=.007',
                                    fc='#F3F4F5' if label=='Current' else PALE,ec='#B9CCD9',lw=.65))
        ax.text(x,.566,label,ha='center',va='center',color=INK if label=='Current' else BLUE,weight='bold')
    ax.text(.5,.31,r'Clamp each trial $q_i+\alpha\Delta q_i$ to joint limits. Evaluate actual weighted TCP residual by FK.',
            ha='center',fontsize=7.5)
    ax.text(.5,.10,r'Compare all six trials and $q_i$ → take the lowest valid cost. Retain $q_i$ on ties.',
            ha='center',fontsize=7.8,weight='bold')
    CHECKS['fig4_transverse_mm'] = float(590*np.sin(np.deg2rad(.1)))
    return fig


def fig5():
    fig = plt.figure(figsize=dimensions(156))
    gs = fig.add_gridspec(3, 2, height_ratios=[1.08,1,1.02], left=.088, right=.975,
                          top=.895, bottom=.062, hspace=.56, wspace=.34)
    pool = data(POOL)
    mask = data(REPAIR/'clearance_mask.npz')
    base_mask = pool['pose_eligible'] & ~pool['environment_collision'] & ~pool['self_collision']
    tight_mask = mask['eligible'] & ~mask['forbidden']
    assert base_mask.shape == tight_mask.shape and np.all(base_mask | ~tight_mask)
    assert base_mask.shape==(64,12) and (base_mask.sum(),tight_mask.sum())==(659,602)
    paths = [POOL.parent/'mesh_on/path.npz', REPAIR/'path.npz']
    old,new = [data(p) for p in paths]
    selected_rows = []
    for saved,available,path in zip([old,new],[base_mask,tight_mask],paths):
        trace = frozen.read(path.parent/'trace.json')
        assert [step['stage'] for step in trace]==['DP']
        matches = np.all(saved['q'][None]==pool['q'],axis=2)
        assert np.all(matches.sum(0)==1)
        rows = matches.argmax(0)
        assert available[rows,np.arange(12)].all()
        selected_rows.append(rows)
    classes = ListedColormap(['#E9EEF2',ORANGE,GREEN])
    handles = [Line2D([0],[0],ls='None',marker='s',color=c,label=t,markersize=5)
               for c,t in [('#E9EEF2','Pose ineligible'),(ORANGE,'Geometry excluded'),(GREEN,'Eligible')]]
    handles.append(Line2D([0],[0],marker='o',color=INK,ms=3.3,label='Saved DP selection'))
    fig.legend(handles=handles,ncol=4,loc='upper center',bbox_to_anchor=(.52,.994),frameon=False)
    for c,(values,label) in enumerate([(base_mask,'Original mesh screening'),(tight_mask,'20 mm source + LOD')]):
        ax = fig.add_subplot(gs[0,c])
        pose_eligible = pool['pose_eligible'] if c==0 else mask['eligible']
        ax.imshow(np.where(pose_eligible,np.where(values,2,1),0),vmin=0,vmax=2,aspect='auto',cmap=classes)
        chosen = selected_rows[c]
        ax.plot(np.arange(12),chosen,'-o',color=INK,ms=3.6,lw=1.15,mec='white',mew=.55,
                path_effects=[patheffects.withStroke(linewidth=2.1,foreground='white')])
        label = f'{label} · {values.sum()}/{values.size}'
        panel_title(ax, ('(a) ' if c == 0 else '') + label)
        yvals = sorted({0,int(chosen[0]),63})
        ax.set(xticks=[0,5,11],xticklabels=[1,6,12],yticks=yvals,yticklabels=np.array(yvals)+1,
               xlabel='Reference target',ylabel='Candidate row' if c == 0 else '')
    CHECKS['fig5_eligible_nodes'] = dict(original=int(base_mask.sum()), margin20=int(tight_mask.sum()),
                                        pool_nodes=base_mask.size, selected_rows_1based=[(r+1).tolist() for r in selected_rows])
    assert np.array_equal(old['target'],new['target'])
    assert np.array_equal(old['T_F_TCP'],new['T_F_TCP'])
    tcp = tool_poses(new['target'],new['T_F_TCP'])
    target = tcp[0,:3] @ ROBOT_VIEW.T
    model = SerialRobot(ROBOT_URDF)
    states = [mesh_pose(model,d['q'][0]) for d in [old,new]]
    extent = mesh_extent(states,target[None])
    group = fig.add_subplot(gs[1,0]); group.axis('off')
    panel_title(group,'(b) Shared TCP target · R12_W002 1/12')
    split = gs[1,0].subgridspec(1,2,wspace=.015)
    for i,(state,color,label) in enumerate(zip(states,[ORANGE,GREEN],['Original','Reselected'])):
        ax = fig.add_subplot(split[i])
        draw_mesh_pose(ax,state,target,color,extent)
        ax.text(.50,-.14,label,transform=ax.transAxes,ha='center',color=color,fontsize=7)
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
    ax.text(.03,.88,r'Midpoint $q_m$ and full-segment bound $B_r$',fontsize=7.6,weight='bold')
    ax.text(.04,.65,r'$D_r(q_m)>\eta_r+B_r/2+\epsilon$',color=GREEN,fontsize=8.3)
    ax.text(.66,.62,'Accept',color=GREEN,fontsize=8.2,weight='bold')
    ax.text(.04,.42,r'$D_r(q_m)\leq\eta_r+\epsilon$',color=RED,fontsize=8.3)
    ax.text(.66,.42,'Reject',color=RED,fontsize=8.2,weight='bold')
    ax.text(.04,.19,'Otherwise',color=BLUE,fontsize=8.3)
    ax.text(.66,.19,'Bisect recursively',color=BLUE,fontsize=7.5,weight='bold')
    ax.text(.03,.008,'Accept if all pairs pass. Reject if any pair fails.',fontsize=7.0,color=GRAY)
    for y,c in [(.675,GREEN),(.445,RED),(.215,BLUE)]: arrow(ax,(.53,y),(.63,y),c)
    control = data('results/v42/controls/crossing/queries.npz')
    ix = np.argsort(control['q'][:,0])
    values = control['distance_m'][ix,0]*1000
    assert np.allclose(values,[900.,0.,900.]) and control['intersection'][ix,0].tolist()==[False,True,False]
    ax = fig.add_subplot(gs[2,1])
    ax.set(xlim=(-1.27,1.27),ylim=(-.66,.67),aspect='equal')
    ax.axis('off')
    panel_title(ax,'Thin-obstacle control · top view')
    ax.add_patch(Rectangle((-.05,-.5),.1,1,facecolor='#D2DBE1',edgecolor=GRAY,lw=.65))
    ax.plot([-1.1,1.1],[0,0],':',color=GRAY,lw=.75)
    for x,value,title in zip(control['q'][ix,0], values, ['Start','Midpoint','End']):
        color = RED if value==0 else GREEN
        ax.add_patch(Rectangle((x-.05,-.05),.1,.1,facecolor=color,edgecolor='white',lw=.55,zorder=4))
        ax.text(x,.26,title,ha='center',fontsize=7.1,weight='bold',color=color)
        ax.text(x,-.26,f'{value:.0f} mm',ha='center',fontsize=7.2,color=color,
                bbox=dict(fc='white',ec='none',pad=.6))
    ax.text(0,-.63,'Actual queried gaps · midpoint intersects',ha='center',fontsize=7.0,color=GRAY)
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
    for cohort,count,color,offset in [('fast_all162_cpp_seed1',152,BLUE,-12),
                                      ('fast_all162_numeric_seed1',159,ORANGE,4)]:
        assert sum(frozen.good(r) and float(r['first_valid_seconds'])<=50
                   for r in rows if r['cohort']==cohort)==count
        axes[1].annotate(f'{count}/162',(50,100*count/162),xytext=(-3,offset),
                         textcoords='offset points',ha='right',color=color,fontsize=7.1,
                         bbox=dict(fc='white',ec='none',alpha=.88,pad=.5))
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
    ax.set_box_aspect(1)
    ratio_position = np.exp(np.log(lim[0]) + .58*np.log(lim[1]/lim[0]))
    ax.annotate('Equal runtime',(ratio_position,ratio_position),xytext=(-5,2),
                textcoords='offset points',rotation=45,ha='right',va='bottom',fontsize=6.5,color=GRAY)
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
    for ax,acceptance in zip(fig.axes,['0.1 mm','0.1°','1']):
        for txt in list(ax.texts):
            if txt.get_text().startswith('First valid'):
                txt.remove()
            elif txt.get_text().startswith('Limit:'):
                txt.set_text(acceptance+' threshold')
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
    fig = plt.figure(figsize=dimensions(122))
    gs = fig.add_gridspec(2,2,left=.105,right=.969,bottom=.16,top=.895,hspace=.64,wspace=.38)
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
    ax.annotate('Required clearance: 20 mm',(20,1.02),xycoords=ax.get_xaxis_transform(),
                xytext=(3,-6),textcoords='offset points',va='top',fontsize=6.7,color=GRAY)
    ax.set(xlim=(0,310),ylim=(3.55,-.55),yticks=y,yticklabels=tags,xlabel='Source surface distance (mm)')
    ax.tick_params(axis='y',labelsize=6.8); ax.grid(axis='x',alpha=.16)
    panel_title(ax,'(b) Source gaps of four repairs')
    marks, labels = ax.get_legend_handles_labels()
    fig.legend(marks,labels,loc='lower center',bbox_to_anchor=(.53,.054),frameon=False,fontsize=6.7,ncol=3,
               columnspacing=.9,handletextpad=.4)
    ax = fig.add_subplot(gs[1,:])
    runtime = np.array([float(r['incremental_seconds']) for r in repairs])
    bars = ax.bar(y,runtime,.51,color=GREEN)
    ax.bar_label(bars,fmt='%.2f s',padding=3,fontsize=7.8)
    panel_title(ax,'(c) Cached-pool reselection time')
    ax.set(xticks=y,xticklabels=tags,ylabel='Incremental time (s)',ylim=(0,9.1))
    ax.grid(axis='y',alpha=.18);ax.set_axisbelow(True)
    fig.text(.5,.025,'Time includes screening, reselection and the planner’s interval check.',
             ha='center',fontsize=7.2,color=GRAY)
    CHECKS['fig9'] = dict(reused=27,reselected=4,accepted=31,incremental_seconds=dict(zip(tags,runtime.tolist())))
    return fig


def nearest_line(ax, uv):
    ax.plot(*uv.T,color='white',lw=2.8,zorder=6)
    ax.plot(*uv.T,color=ORANGE,lw=1.1,ls=(0,(3,1)),zorder=7)
    ax.plot(*uv[0],'o',ms=2.5,color=BLUE,mec='white',mew=.5,zorder=9)
    ax.plot(*uv[1],'o',ms=3.0,mfc='none',mec=ORANGE,mew=1.05,zorder=10)


def fig10():
    directory = V42/'render_compare'
    frames = frozen.frames(directory)
    point_data = frozen.read(PRIVATE/'nearest_points.json')
    assert point_data['render_manifest_sha256']==sha(directory/'render_manifest.json')
    witness = point_data['witnesses']
    fig = plt.figure(figsize=dimensions(135))
    gs = fig.add_gridspec(2,2,left=.020,right=.980,bottom=.085,top=.89,hspace=.31,wspace=.045)
    model = SerialRobot(frozen.source('assets/assumption_robot/robot.urdf'))
    for r,task in enumerate(['R12_W002','R22_W024']):
        pair = [frames[task+'_'+v] for v in ['V41','V42']]
        for attr in ['camera_eye','camera_center','sample_index']:
            assert pair[0][attr]==pair[1][attr]
        paths = [data(f['source_npz']) for f in pair]
        for field in ['target','T_F_TCP','T_C_B0','T_C_O']:
            assert np.array_equal(paths[0][field],paths[1][field])
        zoom_width = 245
        for c,(f,d) in enumerate(zip(pair,paths)):
            q = d['q'][f['sample_index']]
            record = witness[f['key']]
            assert hashlib.sha256(q.tobytes()).hexdigest()==record['q_sha256']==f['q_sha256']
            assert sha(ROOT/f['source_npz'])==record['source_npz_sha256']
            points = np.asarray(record['points_B0_m'])
            assert np.isclose(np.linalg.norm(points[1]-points[0])*1000,record['distance_mm'],atol=1e-6)
            uv = projection(points,f)
            center = uv.mean(0)
            dx,dy = zoom_width/2,zoom_width*.36
            x0,y0 = np.clip(center-[dx,dy],[0,0],[1800-2*dx,1200-2*dy])
            ax = fig.add_subplot(gs[r,c])
            title = (f'({chr(97+2*r+c)}) {task} · 1/{f["sample_count"]} · '
                     + ('original' if c==0 else 'reselected'))
            frame_image(ax,directory,f,title)
            ax.set(xlim=(225,1635),ylim=(1160,155))
            tcp = tool_poses(d['target'][[f['sample_index']]],d['T_F_TCP'])[0]
            cp = projection(tcp[:3],f)[0]
            ax.plot(*cp,'*',ms=9.5,color=PURPLE,mec='white',mew=.85,zorder=9)
            base = model.transforms(q.astype(float))[0]['robot_base'][:3,3] - [0,0,.16]
            slide = projection([base-[.22,0,0],base+[.22,0,0]],f)
            arrow(ax,slide[0],slide[1],BLUE,style='<->')
            ax.text(.02,.025,f'J0 = {q[0]:.3f} m',transform=ax.transAxes,color=BLUE,fontsize=7.2,
                    bbox=dict(fc='white',ec='none',pad=1))
            ax.add_patch(Rectangle((x0,y0),2*dx,2*dy,fc='none',ec=ORANGE,linewidth=.9,zorder=8))
            inset = ax.inset_axes([.025,.640,.316,.340])
            frame_image(inset,directory,f)
            inset.set(xlim=(x0,x0+2*dx),ylim=(y0+2*dy,y0))
            inset.axis('on'); inset.set(xticks=[],yticks=[])
            for spine in inset.spines.values():
                spine.set_visible(True); spine.set_color(ORANGE); spine.set_linewidth(.85)
            nearest_line(inset,uv)
            inset.text(.04,.938,f"{record['distance_mm']:.2f} mm",transform=inset.transAxes,
                       va='top',color=ORANGE,fontsize=7.6,weight='bold',zorder=11,
                       bbox=dict(fc='white',ec='none',pad=1.25))
    handles = [Line2D([0],[0],marker='*',ls='None',color=PURPLE,label='Shared TCP target',ms=8),
               Line2D([0],[0],color=BLUE,ls='-',label='J0 direction'),
               Line2D([0],[0],color=ORANGE,ls='--',label='Projected nearest pair')]
    fig.legend(handles=handles,ncol=3,loc='upper center',bbox_to_anchor=(.5,.988),frameon=False)
    fig.text(.030,.048,'Same reference target and camera within each row. Insets share a fixed magnification.',fontsize=7.3)
    fig.text(.030,.023,'Colored endpoints and distances use source-mesh queries. The car is rendered with visual LOD.',fontsize=7.2,color=GRAY)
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
    directory = PRIVATE/'refined_robot_side_oblique'; frames = frozen.frames(directory)
    old_frames = frozen.frames(OLD/'render_a')
    selected = [frames['R22_W024_'+s] for s in ['start','middle','end']]
    assert all(f['camera_eye']==selected[0]['camera_eye'] for f in selected)
    for frame in selected:
        frozen.check_frame(frame,directory)
        assert frame['q_sha256']==old_frames[frame['key']]['q_sha256']
    manifest = frozen.read(directory/'render_manifest.json')
    assert all(s['mesh_arrays_before']==s['mesh_arrays_after'] and s['source_file_unchanged']
               for s in manifest['scenes'])
    q = data(selected[0]['source_npz'])['q']
    fig = plt.figure(figsize=dimensions(154))
    gs = fig.add_gridspec(2, 1, height_ratios=[1.95,1.02], left=.087,right=.975,top=.948,
                          bottom=.155,hspace=.35)
    scene = gs[0].subgridspec(1,2,width_ratios=[2.05,1],wspace=.05)
    ax = fig.add_subplot(scene[0])
    f = selected[1]
    frame_image(ax,directory,f,'(a) R22_W024 · Isaac Sim scene')
    uv = projection(r22['target'][:,:3],f)
    ax.plot(*uv.T,color=PURPLE,lw=2.0,zorder=5,
            path_effects=[patheffects.withStroke(linewidth=3.5,foreground='white')])
    for idx,label,offset in [(0,'Start',(-24,12)),(len(uv)//2,'TCP 73',(0,-19)),(-1,'End',(18,10))]:
        ax.plot(*uv[idx],'o',ms=4.5,color=PURPLE,mec='white',mew=.8,zorder=7)
        ax.annotate(label,uv[idx],xytext=offset,textcoords='offset points',
                    color=INK,fontsize=7.6,ha='center',
                    bbox=dict(fc='white',ec='none',alpha=.92,pad=1.1),
                    arrowprops=dict(arrowstyle='-',color=PURPLE,lw=.65),zorder=9)
    start, end = uv[[13,67]]
    tangent = end-start
    normal = np.array([tangent[1],-tangent[0]])/np.linalg.norm(tangent)
    direction_start, direction_end = np.array([start,end])+normal*19
    direction = ax.annotate('',direction_end,direction_start,zorder=8,
                            arrowprops=dict(arrowstyle='-|>',color=PURPLE,lw=1.2,mutation_scale=10,
                                            shrinkA=0,shrinkB=0))
    direction.arrow_patch.set_path_effects([patheffects.withStroke(linewidth=2.7,foreground='white')])
    ax.text(.02,.022,'Clearance-reselected path · 144 saved commands',
            transform=ax.transAxes,fontsize=7.3,color=PURPLE,bbox=dict(fc='white',ec='none',pad=1.4))
    seq = scene[1].subgridspec(3,1,hspace=.15)
    for c,f in enumerate(selected):
        ax = fig.add_subplot(seq[c])
        index = f['sample_index']
        frame_image(ax,directory,f)
        ax.set(xlim=(75,1725),ylim=(1150,58))
        point = projection(r22['target'][index,:3],f)[0]
        ax.plot(*point,marker='*',color=PURPLE,mec='white',mew=.7,ms=6,zorder=6)
        ax.text(.02,.04,f'{["Start","Middle","End"][c]} {index+1}/144 · J0 {q[index,0]:.3f} m',
                transform=ax.transAxes,fontsize=6.7,color=INK,bbox=dict(fc='white',ec='none',pad=1))
        if c==0: panel_title(ax,'(b) Saved motion states')
    plots = gs[1].subgridspec(1,3,wspace=.46)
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
    panel_title(ax,'(c) Projected reference and\nmeasured TCP paths')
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
                'scripts/paper_submission_8fig.py','scripts/v42_render_comparison.py','scripts/render_paper_final_v3.py',
                'scripts/paper_ori2_nearest.py','scripts/paper_ori2_figures.py']:
        frozen.source(src)
    files = {}
    pdfs = []
    for i,(fn,stem) in enumerate(zip([fig1,fig2,fig3,fig4,fig5,fig6,fig7,fig8,fig9,fig10,fig11],STEMS),1):
        name = f'Fig{i:02d}_{stem}'
        fig = fn() if i!=7 else None
        for ext in ['pdf','svg','png']:
            p = output/f'{name}.{ext}'
            if fig is None:
                origin = frozen.source(FROZEN_EXPORT/p.name)
                shutil.copyfile(origin,p)
                assert sha(origin)==sha(p)
            else:
                fig.savefig(p,dpi=600)
            files[p.name] = sha(p)
        if fig is not None: plt.close(fig)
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
    parser.add_argument('--output',type=Path,default=PRIVATE/'figures_refined')
    main(parser.parse_args().output)
