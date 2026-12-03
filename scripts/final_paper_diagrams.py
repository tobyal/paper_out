"""Final paper context, kinematics, framework and private figure composition.

Only reads frozen industrial assets and saved commands. No planning or training.
Isaac images are supplemented by explicitly identified vector projections of
the same reference path, so car occlusion does not erase the process geometry.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from PIL import Image
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle
from matplotlib import patheffects
from matplotlib.ticker import MaxNLocator
import final_paper_experiments as fp
from industrial_cppflow.robot import SerialRobot
from industrial_cppflow.geometry import tool_poses,pose_matrix

ROOT=fp.ROOT;PUBLIC=fp.OUT;PRIVATE=fp.PRIVATE
BLUE=fp.BLUE;ORANGE=fp.ORANGE;GREEN=fp.GREEN;GRAY=fp.GRAY
TEAL='#178C92';INK='#27333C';LIGHT='#EEF3F7';RED='#BB404F'
plt.rcParams.update({'text.color':INK,'axes.labelcolor':INK,'axes.titlecolor':INK})


def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def box(ax,x,y,w,h,text,face='white',edge='#A8B2BA',size=8.5,bold=False):
    p=FancyBboxPatch((x,y),w,h,boxstyle='round,pad=0.004,rounding_size=0.008',
        linewidth=.85,edgecolor=edge,facecolor=face,zorder=2)
    ax.add_patch(p);ax.text(x+w/2,y+h/2,text,ha='center',va='center',fontsize=size,
        weight='bold' if bold else 'normal',linespacing=1.32,zorder=3)
    return p


def arrow(ax,start,end,color=GRAY,ls='-',lw=.95):
    a=FancyArrowPatch(start,end,arrowstyle='-|>',mutation_scale=8,linewidth=lw,color=color,linestyle=ls,zorder=1)
    ax.add_patch(a)


def framework():
    fig,ax=plt.subplots(figsize=(175/25.4,166/25.4));ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off')
    ax.text(.5,.982,'Single-robot Cartesian path planning: 1P + 6R',ha='center',weight='bold',fontsize=10)
    box(ax,.10,.884,.80,.063,'RAPID TCP poses + nominal frames + ABB model / joint bounds',face=LIGHT)
    arrow(ax,(.5,.884),(.5,.866))
    box(ax,.18,.797,.64,.065,'Frame preparation: TCP references → flange targets\nOne reference path; fixed nominal tool transform',size=8.3)
    arrow(ax,(.5,.797),(.5,.776))
    box(ax,.18,.706,.64,.065,'IKFlow sampling: K approximate joint paths\nEach latent code is shared along its candidate path',face=LIGHT,edge=BLUE)
    # Two evaluated branches, not serial modules or concurrently moving robots.
    ax.add_patch(FancyBboxPatch((.016,.075),.463,.587,boxstyle='round,pad=.006',facecolor='#F5F8FB',edgecolor='#C5D3E0',lw=.8,zorder=0))
    ax.add_patch(FancyBboxPatch((.521,.075),.463,.587,boxstyle='round,pad=.006',facecolor='#F3F8F6',edgecolor='#C3D7CD',lw=.8,zorder=0))
    ax.text(.247,.637,'A  Fast kinematic mode',ha='center',weight='bold',fontsize=9)
    ax.text(.752,.637,'B  Mesh-constrained mode',ha='center',weight='bold',fontsize=9)
    arrow(ax,(.30,.706),(.247,.657),color=BLUE);arrow(ax,(.70,.706),(.752,.657),color=GREEN)
    arrow(ax,(.247,.615),(.247,.598),color=BLUE);arrow(ax,(.752,.615),(.752,.598),color=GREEN)
    box(ax,.065,.523,.365,.075,'Dynamic programming (DP)\nPhysical joint differences',size=8.5)
    arrow(ax,(.247,.523),(.247,.494),color=BLUE)
    ax.text(.247,.477,'Contribution 1',ha='center',color=BLUE,weight='bold',fontsize=8.3)
    box(ax,.065,.325,.365,.137,'TCP bounded-scale optimization\nSO(3) pose residual · joint scaling\nBounded updates · backtracking\nAlternating pose / path-difference LM',face='#E5EEF6',edge=BLUE,size=8.15,bold=False)
    arrow(ax,(.247,.325),(.247,.295),color=BLUE)
    box(ax,.065,.222,.365,.073,'Acceptance\nTCP pose + joint limits + MJAC',size=8.3)
    arrow(ax,(.247,.222),(.247,.193),color=BLUE)
    box(ax,.065,.112,.365,.080,'Kinematically valid joint path\nor recorded failure / timeout',face='white',edge=BLUE,size=8.3)
    # Actual fast-mode failure retry returns to candidate accumulation and DP.
    ax.plot([.065,.036,.036,.15],[.258,.258,.737,.737],color=BLUE,ls='--',lw=.8,zorder=1)
    arrow(ax,(.15,.737),(.18,.737),color=BLUE,ls='--')
    ax.text(.046,.405,'Failure: add candidates within budget',rotation=90,ha='center',va='center',fontsize=7.2,color=BLUE)
    box(ax,.570,.523,.365,.075,'TCP pose refinement\nPose / joint-limit eligibility',size=8.5)
    arrow(ax,(.752,.523),(.752,.493),color=GREEN)
    ax.text(.752,.477,'Contribution 2: industrial mesh feedback',ha='center',color=GREEN,weight='bold',fontsize=8.0)
    box(ax,.570,.375,.365,.087,'Source-mesh node checks\nSelf / vehicle intersections → hard mask',face='#E6F0EA',edge=GREEN,size=8.1)
    arrow(ax,(.752,.375),(.752,.352),color=GREEN)
    box(ax,.570,.287,.365,.065,'DP on eligible, mesh-free nodes\nForbidden nodes carry infinite cost',size=8.1)
    arrow(ax,(.752,.287),(.752,.263),color=GREEN)
    box(ax,.570,.161,.365,.102,'TCP / continuity LM as needed\nAcceptance: pose + limits + MJAC\n+ sampled mesh checks',face='#E6F0EA',edge=GREEN,size=8.1)
    arrow(ax,(.752,.161),(.752,.143),color=GREEN)
    ax.text(.752,.107,'Mesh-valid sampled path / recorded failure',ha='center',va='center',fontsize=8.0)
    # Same scene supports screening and final acceptance; no collision-gradient arrow.
    ax.plot([.935,.962,.962,.935],[.419,.419,.210,.210],color=GREEN,ls='--',lw=.8)
    arrow(ax,(.962,.210),(.935,.210),color=GREEN,ls='--')
    ax.text(.973,.317,'Same mesh scene',rotation=90,ha='center',va='center',fontsize=7.1,color=GREEN)
    ax.text(.5,.038,'Two separately evaluated configurations; one 7-DoF joint path per task.',ha='center',fontsize=8.5)
    fig.subplots_adjust(left=.018,right=.982,bottom=.015,top=.995)
    fp.save(fig,'M3_planning_framework')


def project(points,frame):
    p=np.atleast_2d(points)-np.asarray(frame['camera_eye'])
    depth=-(p@np.asarray(frame['camera_direction']))
    assert np.all(depth>0)
    u=(p@np.asarray(frame['camera_right']))/depth/frame['tan_half_fov'][0]
    v=(p@np.asarray(frame['camera_up']))/depth/frame['tan_half_fov'][1]
    return np.c_[(u+1)*900,(1-v)*600]


def read_npz(path):
    with np.load(path) as d:return {k:d[k] for k in d.files}


def ref_tcp(data):return data['nominal_tcp_target'] if 'nominal_tcp_target' in data else tool_poses(data['target'],data['T_F_TCP'])


def image_panel(ax,frame,render,title=None,overlay=True):
    file=render/frame['image'];assert sha(file)==frame['image_sha256']
    ax.imshow(Image.open(file));ax.set(xlim=(0,1800),ylim=(1200,0));ax.axis('off')
    if title:ax.set_title(title,loc='left',fontsize=8.5,pad=4)
    if overlay:
        data=read_npz(ROOT/frame['source_npz']);target=ref_tcp(data);xy=project(target[:,:3],frame)
        line,=ax.plot(xy[:,0],xy[:,1],color=TEAL,lw=1.45,zorder=6)
        line.set_path_effects([patheffects.Stroke(linewidth=2.7,foreground='white',alpha=.9),patheffects.Normal()])
        i=frame['sample_index'];ax.plot(*xy[i],marker='o',ms=3.1,mfc=TEAL,mec='white',mew=.6,zorder=7)


def projected_arrow(ax,frame,start,end,color=GRAY,lw=1.1,ms=9):
    xy=project([start,end],frame)
    ax.add_patch(FancyArrowPatch(xy[0],xy[1],arrowstyle='-|>',mutation_scale=ms,linewidth=lw,color=color,zorder=6))
    return xy


def triad(ax,frame,T,label,length=.16,offset=(5,-7)):
    colors=['#A95552','#57866C','#4673A0'];o=T[:3,3]
    for j,c in enumerate(colors):projected_arrow(ax,frame,o,o+T[:3,j]*length,c,.9,7)
    xy=project(o,frame)[0];ax.annotate(label,xy,xytext=offset,textcoords='offset points',fontsize=8,color=INK,
        bbox=dict(fc='white',ec='none',alpha=.85,pad=.5),zorder=7)


def context_figure(lookup,render):
    fig=plt.figure(figsize=(175/25.4,135/25.4))
    # Source numbering image is embedded unchanged; it supplies context only.
    ax=fig.add_axes([.02,.49,.32,.45]);file=ROOT/'data/raw/涂装工站/机器人编号位置示意图.png'
    ax.imshow(Image.open(file));ax.axis('off');ax.set_anchor('N');ax.set_title('(a) Source station context',loc='left',fontsize=9,pad=5)
    ax.add_patch(Rectangle((180,475),210,360,fill=False,edgecolor=BLUE,linewidth=1.4))
    ax.text(.02,-.065,'R11 selected for illustration',transform=ax.transAxes,color=BLUE,fontsize=8)
    ax=fig.add_axes([.37,.46,.62,.49]);frame=lookup['R11_W002_middle']
    image_panel(ax,frame,render,'(b) Single-robot research object: ABB 6R + 1P')
    ax.text(.04,.02,'R11_W002 · saved dense node 210/418',transform=ax.transAxes,fontsize=8,bbox=dict(fc='white',ec='none',alpha=.8))
    fig.add_artist(FancyArrowPatch((.33,.58),(.405,.58),transform=fig.transFigure,arrowstyle='-|>',mutation_scale=10,color=BLUE,lw=1.2))
    ax=fig.add_axes([.05,.10,.43,.30],projection='3d')
    data=read_npz(ROOT/frame['source_npz']);target=ref_tcp(data);p=(target[:,:3]-target[0,:3])*1000
    ax.plot(*p.T,color=TEAL,lw=1.7)
    for i,m in [(0,'o'),(len(p)//2,'^'),(len(p)-1,'s')]:ax.scatter(*p[i],marker=m,s=16,color=TEAL,edgecolor='white',linewidth=.4)
    ax.set_title('(c) Reference TCP path',loc='left',fontsize=8.8,pad=1)
    ax.set(xlabel='Delta x (mm)',ylabel='Delta y (mm)',zlabel='Delta z (mm)')
    for label in [ax.xaxis.label,ax.yaxis.label,ax.zaxis.label]:label.set_fontsize(8)
    for axis in [ax.xaxis,ax.yaxis,ax.zaxis]:axis.set_major_locator(MaxNLocator(3))
    ax.tick_params(labelsize=7,pad=0);ax.xaxis.labelpad=0;ax.yaxis.labelpad=0;ax.zaxis.labelpad=0
    center=(p.max(0)+p.min(0))/2;lim=max(np.ptp(p,axis=0))*.58
    ax.set_xlim(center[0]-lim,center[0]+lim);ax.set_ylim(center[1]-lim,center[1]+lim);ax.set_zlim(center[2]-lim,center[2]+lim);ax.set_box_aspect((1,1,1))
    ax.view_init(elev=24,azim=-58)
    ax=fig.add_axes([.55,.075,.42,.28]);ax.axis('off')
    ax.text(0,.95,'One independent planning problem',weight='bold',fontsize=9,va='top')
    ax.text(0,.74,'q = [d, q1, q2, q3, q4, q5, q6]\n1 linear external axis + 6 rotary axes\n\nTeal: reference TCP projection\nCircle / triangle / square: start / middle / end\nPath axes: B0; origin at reference start',fontsize=8.3,va='top',linespacing=1.5)
    fp.save(fig,'M1_station_single_robot_path',private=True)
    return dict(numbering_image=str(file.relative_to(ROOT)),numbering_image_sha256=sha(file),selected_render=frame['key'])


def kinematics_figure(lookup,render):
    model=SerialRobot(ROOT/'assets/assumption_robot/robot.urdf');frame=lookup['R11_W002_kinematics']
    data=read_npz(ROOT/frame['source_npz']);q=data['q'][frame['sample_index']]
    matrices,origins,axes=model.transforms(q);F=matrices['flange'];TCP=F@data['T_F_TCP']
    fig=plt.figure(figsize=(175/25.4,124/25.4));ax=fig.add_axes([.015,.18,.60,.77])
    image_panel(ax,frame,render,'(a) Reconstructed ABB chain at a saved configuration',overlay=False)
    # Axis origins/directions come directly from the same URDF FK.
    label_positions=[(.86,.17),(.90,.47),(.78,.79),(.20,.88),(.10,.46),(.12,.28)]
    for j in range(1,7):
        point=origins[j];axis=axes[j];line=project([point-axis*.075,point+axis*.075],frame)
        ax.plot(line[:,0],line[:,1],ls='--',color=BLUE,lw=1,zorder=6)
        xy=project(point+axis*.075 if j in [5,6] else point,frame)[0];ax.plot(*xy,'o',ms=3,mfc='white',mec=BLUE,zorder=6)
        ax.annotate(f'J{j}',xy,xytext=label_positions[j-1],textcoords='axes fraction',ha='center',fontsize=8.5,color=BLUE,
            arrowprops=dict(arrowstyle='-',color=BLUE,lw=.75),bbox=dict(fc='white',ec='none',alpha=.85,pad=.8),zorder=7)
    # Prismatic direction is illustrative only; no synthetic rail mesh is added.
    base=matrices['robot_base'][:3,3];start=base+np.array([-.35,0,.04]);end=base+np.array([.50,0,.04])
    xy=project([start,end],frame);ax.add_patch(FancyArrowPatch(xy[0],xy[1],arrowstyle='<->',mutation_scale=9,color=TEAL,lw=1.3,zorder=6))
    ax.annotate('J0: d along +X',xy.mean(0),xytext=(0,-16),textcoords='offset points',ha='center',fontsize=8,color=TEAL,
        bbox=dict(fc='white',ec='none',pad=.7),zorder=7)
    triad(ax,frame,F,'F',.20,(4,-10));triad(ax,frame,TCP,'TCP',.20,(6,7))
    a,b=project([F[:3,3],TCP[:3,3]],frame);ax.plot([a[0],b[0]],[a[1],b[1]],color=GRAY,ls=':',lw=1.1,zorder=5)
    ax=fig.add_axes([.65,.22,.32,.70]);ax.axis('off');ax.set(xlim=(0,1),ylim=(0,1))
    ax.text(.5,.98,'(b) Coordinate relationships',ha='center',weight='bold',fontsize=8.8)
    nodes=[(.78,'B0  |  rail-zero frame'),(.56,'B  |  moving robot base'),(.34,'F  |  flange frame'),(.12,'TCP  |  nominal tool frame')]
    for y,label in nodes:box(ax,.02,y,.96,.11,label,face=LIGHT,size=8.1)
    labels=[r'$T_x(d)$',r'$^{B}T_F(q_{1:6})$',r'$^{F}T_{TCP}$ (nominal)']
    for k,txt in enumerate(labels):
        y1=nodes[k][0];y2=nodes[k+1][0]+.11;arrow(ax,(.5,y1),(.5,y2),color=TEAL if k==0 else BLUE)
        ax.text(.57,(y1+y2)/2,txt,va='center',fontsize=7.5,color=GRAY)
    ax.text(.5,.02,'1P + 6R = 7 DoF',ha='center',fontsize=9,weight='bold')
    fig.text(.035,.115,r'$^{B0}T_{TCP}(q)=T_x(d)\,{}^{B}T_F(q_{1:6})\,{}^{F}T_{TCP}$',fontsize=10)
    fig.text(.035,.059,r'$^{B0}T_{TCP,i}=(^{C}T_{B0})^{-1}\,{}^{C}T_O\,{}^{O}T_{TCP,i}$',fontsize=10)
    fig.text(.61,.10,'C: CAD frame   O: process frame',fontsize=8.1)
    fig.text(.61,.05,'Nominal tool offset: 0.59 m',fontsize=8.1)
    fp.save(fig,'M2_seven_dof_frames',private=True)
    return dict(task='R11_W002',sample_index=frame['sample_index'],source_npz_sha256=frame['source_npz_sha256'],urdf_sha256=sha(model.urdf),
        chain_max_fk_difference_mm=float(np.linalg.norm(F[:3,3]-data['poses'][frame['sample_index'],:3])*1000),
        nominal_TCP_offset_m=data['T_F_TCP'][:3,3].tolist(),joint_types=model.types)


def experimental_composites(lookup,render):
    fig,axes=plt.subplots(2,2,figsize=(175/25.4,120/25.4))
    for row,(task,n,generation) in enumerate([('R12_W005',174,'V3'),('R22_W024',131,'V4.1')]):
        for col,variant in enumerate(['mesh_off','mesh_on']):
            frame=lookup[task+'_'+variant];mode='Gen. post-check' if col==0 else 'Gen. mesh-on'
            title=f'({chr(97+row*2+col)}) {task} ({generation}) · {mode}\nEnvironment intersections: '+(str(n) if col==0 else '0')+f'/{n} states'
            image_panel(axes[row,col],frame,render,title)
            axes[row,col].text(.02,.025,f'Node {frame["sample_index"]+1}/{n}',transform=axes[row,col].transAxes,fontsize=7.7,bbox=dict(fc='white',ec='none',alpha=.85))
    fig.text(.02,.021,'Red: FCL-intersecting link 4. Teal: reference TCP projection (annotation overlay).',fontsize=8)
    fig.subplots_adjust(left=.015,right=.985,bottom=.065,top=.91,wspace=.035,hspace=.23)
    fp.save(fig,'E4_02_mesh_configuration_cases',private=True)
    fig,axes=plt.subplots(2,3,figsize=(175/25.4,97/25.4))
    for row,task in enumerate(['R11_W002','R22_W024']):
        for col,phase in enumerate(['start','middle','end']):
            frame=lookup[task+'_'+phase]
            image_panel(axes[row,col],frame,render,f'({chr(97+row*3+col)}) {task}\nDense node {frame["sample_index"]+1}/{frame["sample_count"]}')
    fig.text(.02,.025,'Saved commands; fixed view per task. Teal: reference TCP projection. Index is not production time.',fontsize=7.7)
    fig.subplots_adjust(left=.01,right=.99,bottom=.08,top=.91,wspace=.035,hspace=.26)
    fp.save(fig,'E5_01_isaac_motion',private=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--render-dir',type=Path);args=p.parse_args()
    PUBLIC.mkdir(parents=True,exist_ok=True);framework()
    inputs=['src/industrial_cppflow/stable_lm.py','src/industrial_cppflow/tcp_optimization.py','src/industrial_cppflow/upstream_adapter.py','scripts/plan_cppflow.py','scripts/v4_collision_plan.py']
    report=dict(status='PASSED',scope='One independently planned 1P+6R robot',source_hashes={s:sha(ROOT/s) for s in inputs},script_sha256=sha(__file__),framework='Two separate evaluated modes; no mesh gradient or merged bounded-mesh algorithm asserted')
    if args.render_dir:
        render=args.render_dir.resolve();manifest=json.loads((render/'render_manifest.json').read_text());assert manifest['status']=='PASSED' and len(manifest['frames'])==11
        lookup={f['key']:f for f in manifest['frames']};PRIVATE.mkdir(parents=True,exist_ok=True)
        report['context']=context_figure(lookup,render)
        kinematics=kinematics_figure(lookup,render);assert kinematics['chain_max_fk_difference_mm']<1e-6
        experimental_composites(lookup,render)
        private=dict(kinematics=kinematics,render_manifest_sha256=sha(render/'render_manifest.json'),projected_curve='Exact saved reference TCP points projected through each recorded camera; overlay intentionally visible through body occlusion')
        (PRIVATE/'diagram_geometry_verification.json').write_text(json.dumps(private,indent=2))
        report['private_diagrams_verified']=True
    (PUBLIC/'diagram_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
