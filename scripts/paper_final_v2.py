"""Small final figure revision: all assigned reference paths, framework, saved q.

Writes a new version; all other figures and scalar tables are copied byte-for-
byte from the preceding delivery. No algorithm experiments or planning calls.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np
from PIL import Image
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from matplotlib.lines import Line2D
from matplotlib import patheffects
from matplotlib.ticker import MaxNLocator,ScalarFormatter
import final_paper_diagrams as old
from final_paper_diagrams import box,arrow,BLUE,ORANGE,GREEN,GRAY,LIGHT,INK,TEAL
from paper_final_v2_data import ROOT,EXPECTED,load_assigned_references,sha

PUBLIC=ROOT/'results/paper_final_v2';PRIVATE=ROOT/'results/paper_final_v2_private'
OLD_PUBLIC=ROOT/'results/paper_final';OLD_PRIVATE=ROOT/'results/paper_final_private'
ROBOT_COLORS={'R11':'#426C96','R12':'#B67A49','R21':'#248A79','R22':'#8F63A5'}
ROBOT_STYLES={'R11':'-','R12':'-','R21':(0,(4,1.3)),'R22':(0,(4,1.3))}

def save(fig,name,private=False):
    base=PRIVATE if private else PUBLIC;base.mkdir(parents=True,exist_ok=True)
    for ext in ['pdf','svg','png']:fig.savefig(base/(name+'.'+ext),dpi=600)
    plt.close(fig)

def framework():
    fig,ax=plt.subplots(figsize=(175/25.4,208/25.4));ax.set(xlim=(0,1),ylim=(-.15,1.20));ax.axis('off')
    ax.text(.5,1.174,'Single-robot Cartesian path planning: 1P + 6R',ha='center',weight='bold',fontsize=10)
    box(ax,.10,1.082,.80,.063,'Assigned RAPID TCP path + nominal frames + ABB model / joint bounds',face=LIGHT,size=8.2)
    arrow(ax,(.5,1.082),(.5,1.061))
    box(ax,.18,.987,.64,.070,'Reference-path discretization: 5 mm / 2 deg\nLinear position interpolation + quaternion SLERP',size=8.3)
    arrow(ax,(.5,.987),(.5,.964))
    box(ax,.18,.890,.64,.070,'Nominal frame preparation: TCP references → flange targets\nOne assigned task; fixed nominal tool transform',size=8.1)
    arrow(ax,(.5,.890),(.5,.863))
    box(ax,.18,.794,.64,.065,'IKFlow sampling: K approximate joint paths\nEach latent code is shared along its candidate path',face=LIGHT,edge=BLUE)
    # Two evaluated branches, not serial modules or concurrently moving robots.
    ax.add_patch(FancyBboxPatch((.016,.075),.463,.587,boxstyle='round,pad=.006',facecolor='#F5F8FB',edgecolor='#C5D3E0',lw=.8,zorder=0))
    ax.add_patch(FancyBboxPatch((.521,.075),.463,.587,boxstyle='round,pad=.006',facecolor='#F3F8F6',edgecolor='#C3D7CD',lw=.8,zorder=0))
    ax.text(.247,.637,'A  Fast kinematic mode',ha='center',weight='bold',fontsize=9)
    ax.text(.752,.637,'B  Mesh-constrained mode',ha='center',weight='bold',fontsize=9)
    arrow(ax,(.30,.794),(.247,.657),color=BLUE);arrow(ax,(.70,.794),(.752,.657),color=GREEN)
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
    ax.plot([.065,.036,.036,.15],[.258,.258,.827,.827],color=BLUE,ls='--',lw=.8,zorder=1)
    arrow(ax,(.15,.827),(.18,.827),color=BLUE,ls='--')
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
    ax.text(.5,.723,'Two separately evaluated modes',ha='center',fontsize=8.0,color=GRAY)
    # The saved validation set consists of representative mesh-on paths only.
    ax.plot([.752,.752,.5],[.085,.012,.012],color=GREEN,lw=.9,zorder=1)
    arrow(ax,(.5,.012),(.5,-.014),color=GREEN)
    box(ax,.12,-.112,.76,.094,'Representative saved mesh-on paths: simulation validation\nJoint-path densification → independent FCL + Isaac Sim replay\nTCP pose-error checks against the reference path',face=LIGHT,edge=GREEN,size=8.0)
    ax.text(.5,-.139,'Representative subset; Industrial Nominal Simulation.',ha='center',fontsize=7.8)
    fig.subplots_adjust(left=.018,right=.982,bottom=.015,top=.995)
    save(fig,'M3_planning_framework')


def projection(points,frame):
    p=np.atleast_2d(points)-np.asarray(frame['camera_eye']);z=-(p@np.asarray(frame['camera_direction']));assert min(z)>0
    w,h=frame['render_resolution'];u=p@np.asarray(frame['camera_right'])/z/frame['tan_half_fov'][0];v=p@np.asarray(frame['camera_up'])/z/frame['tan_half_fov'][1]
    return np.c_[(u+1)*w/2,(1-v)*h/2]


def assigned_panel(ax,frame,scene,curves,title):
    file=scene/frame['image'];assert sha(file)==frame['image_sha256'];w,h=frame['render_resolution']
    ax.imshow(Image.open(file));ax.set(xlim=(0,w),ylim=(h,0));ax.axis('off');ax.set_title(title,loc='left',fontsize=8.5,pad=5)
    for c in curves:
        xy=projection(c['xyz'],frame);robot=c['robot_id']
        line,=ax.plot(*xy.T,color=ROBOT_COLORS[robot],lw=.85,linestyle=ROBOT_STYLES[robot],zorder=6)
        line.set_path_effects([patheffects.Stroke(linewidth=1.35,foreground='white',alpha=.65),patheffects.Normal()])


def context_figure(scene,curves):
    manifest=json.loads((scene/'render_manifest.json').read_text());frames={f['key']:f for f in manifest['frames']}
    fig=plt.figure(figsize=(175/25.4,165/25.4))
    handles=[Line2D([0],[0],color=ROBOT_COLORS[r],ls=ROBOT_STYLES[r],lw=1.5,label=f'{r}: {EXPECTED[r]} paths') for r in EXPECTED]
    fig.legend(handles=handles,loc='upper center',bbox_to_anchor=(.5,.995),ncol=4,frameon=False,fontsize=8.1,columnspacing=1.2,handlelength=2.4)
    ax=fig.add_axes([.025,.435,.95,.485]);assigned_panel(ax,frames['oblique'],scene,curves,'(a) Existing assignment: 162 reference paths in one nominal body scene')
    ax=fig.add_axes([.025,.105,.455,.275]);assigned_panel(ax,frames['top'],scene,curves,'(b) Top view of the same assigned paths')
    reused=PRIVATE/'reused_nodes';m=json.loads((reused/'render_manifest.json').read_text());frame=next(f for f in m['frames'] if f['key']=='R11_W002_middle')
    ax=fig.add_axes([.52,.105,.455,.275]);old.image_panel(ax,frame,reused,'(c) One task: R11_W002 · 1P + 6R',overlay=False)
    data=old.read_npz(ROOT/frame['source_npz']);xy=projection(old.ref_tcp(data)[:,:3],frame)
    line,=ax.plot(*xy.T,color=ROBOT_COLORS['R11'],lw=1.45,zorder=6)
    line.set_path_effects([patheffects.Stroke(linewidth=2.7,foreground='white'),patheffects.Normal()])
    ax.plot(*xy[frame['sample_index']],marker='o',ms=3.1,mfc=BLUE,mec='white',mew=.6,zorder=7)
    ax.text(.02,.015,'Saved node 210/418',transform=ax.transAxes,fontsize=7.7,bbox=dict(fc='white',ec='none',alpha=.85,pad=1))
    fig.text(.025,.064,'Given allocation; independent planning for one slide-mounted 6R robot.',fontsize=8.4)
    fig.text(.025,.030,'Reference TCP projections; occluded segments are retained as annotations.',fontsize=8.0,color=GRAY)
    save(fig,'M1_station_single_robot_path',True)


def joint_figure():
    source=ROOT/'results/v4/validation/R11_W002/dense/reference.npz';measurements=ROOT/'results/v4/validation/R11_W002/isaac/measurements.npz'
    with np.load(source) as d:q=d['q'].copy();names=d['joint_names'].tolist()
    with np.load(measurements) as d:assert np.array_equal(q,d['q'])
    assert q.shape==(418,7) and np.isfinite(q).all();s=np.arange(len(q))/(len(q)-1)
    values=np.c_[q[:,0]*1000,np.rad2deg(q[:,1:])]
    fig=plt.figure(figsize=(175/25.4,137/25.4));gs=fig.add_gridspec(3,3,height_ratios=[.9,1,1],left=.10,right=.98,bottom=.11,top=.88,hspace=.70,wspace=.52)
    axes=[fig.add_subplot(gs[0,:])]+[fig.add_subplot(gs[1+i//3,i%3]) for i in range(6)]
    for j,ax in enumerate(axes):
        ax.plot(s,values[:,j],color=TEAL if j==0 else BLUE,lw=1.15)
        ax.axvline(s[len(q)//2],color=GRAY,lw=.6,ls=':',alpha=.65)
        ax.set_xlim(0,1);ax.set_xticks([0,.5,1]);ax.yaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_formatter(ScalarFormatter(useOffset=False))
        ax.set_title('(a) J0: linear slide' if j==0 else f'({chr(97+j)}) J{j}: rotary joint',loc='left',fontsize=8.3,pad=4)
        ax.set_ylabel('d (mm)' if j==0 else f'q{j} (deg)',fontsize=8.2);ax.grid(alpha=.17)
        ax.tick_params(labelsize=7.5)
    fig.text(.5,.965,'R11_W002 · saved 7-DoF joint path (V4.1, seed 1)',ha='center',weight='bold',fontsize=9.4)
    fig.text(.5,.925,'418 saved dense commands; dotted marker: node 210/418',ha='center',fontsize=8.2,color=GRAY)
    fig.text(.5,.045,'Normalized saved-path index i/(N − 1)',ha='center',fontsize=8.5)
    save(fig,'E5_04_joint_path_optional',True)
    csv=PRIVATE/'E5_04_joint_path_values.csv';np.savetxt(csv,np.c_[np.arange(len(q)),s,values],delimiter=',',header='index,normalized_index,d_mm,q1_deg,q2_deg,q3_deg,q4_deg,q5_deg,q6_deg',comments='',fmt='%.17g')
    return dict(task='R11_W002',source_npz=source.relative_to(ROOT).as_posix(),source_npz_sha256=sha(source),measurement_npz=measurements.relative_to(ROOT).as_posix(),measurement_npz_sha256=sha(measurements),
        q_sha256=hashlib.sha256(q.tobytes()).hexdigest(),joint_names=names,samples=len(q),min_values_mm_deg=values.min(0).tolist(),max_values_mm_deg=values.max(0).tolist(),
        plotting='All saved samples, absolute joint coordinates; no smoothing, resampling or angular unwrapping; independent y scales; normalized index is not time',csv_sha256=sha(csv))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--scene-dir',type=Path,required=True);a=p.parse_args();scene=a.scene_dir.resolve()
    PUBLIC.mkdir(parents=True,exist_ok=True);PRIVATE.mkdir(parents=True,exist_ok=True)
    # Preserve all other figures/tables, including their exact PDF/SVG bytes.
    for base,dest in [(OLD_PUBLIC,PUBLIC),(OLD_PRIVATE,PRIVATE)]:
        for f in base.iterdir():
            if f.is_file() and f.suffix in ['.pdf','.svg','.png','.csv'] and not f.name.startswith(('review_','detail_','M1_','M3_')):shutil.copy2(f,dest/f.name)
    for old_name,new_name in [('figure_verification.json','baseline_numeric_verification.json'),('diagram_verification.json','baseline_diagram_verification.json'),('delivery_verification.json','baseline_delivery_verification.json')]:shutil.copy2(OLD_PUBLIC/old_name,PUBLIC/new_name)
    reused=PRIVATE/'reused_nodes'
    if not reused.exists():
        reused.mkdir();delivery=json.loads((OLD_PRIVATE/'DELIVERY.json').read_text());old_render=OLD_PRIVATE/delivery['selected_render_directory']
        m=json.loads((old_render/'render_manifest.json').read_text())
        for f in [old_render/'render_manifest.json']+[old_render/x['image'] for x in m['frames']]:shutil.copy2(f,reused/f.name)
    curves,audit=load_assigned_references();scene_manifest=json.loads((scene/'render_manifest.json').read_text());assert scene_manifest['status']=='PASSED'
    assert json.loads((scene/'reference_path_audit.json').read_text())==audit
    context_figure(scene,curves);framework();joint=joint_figure()
    sources=['src/industrial_cppflow/preprocessing.py','src/industrial_cppflow/geometry.py','src/industrial_cppflow/nominal.py',
        'src/industrial_cppflow/upstream_adapter.py','src/industrial_cppflow/stable_lm.py','src/industrial_cppflow/tcp_optimization.py',
        'scripts/plan_cppflow.py','scripts/v4_collision_plan.py','scripts/prepare_dense_replay.py','scripts/isaac_validate_robot.py']
    private=dict(reference_paths=audit,joint_path=joint,scene_directory=scene.name,scene_manifest_sha256=sha(scene/'render_manifest.json'))
    (PRIVATE/'revision_geometry_verification.json').write_text(json.dumps(private,indent=2))
    public=dict(status='PASSED',script_sha256=sha(__file__),data_reader_sha256=sha(ROOT/'scripts/paper_final_v2_data.py'),source_hashes={p:sha(ROOT/p) for p in sources},
        counts=audit['counts'],total_assigned_paths=162,scope='Existing assignment; one independently planned 1P+6R robot per task; Industrial Nominal Simulation',
        modified_figures=['M1_station_single_robot_path','M3_planning_framework'],new_optional_figure='E5_04_joint_path_optional',
        framework_validation='Representative saved mesh-on paths only; existing densification/FCL/Isaac evidence, not validation of every task or fast-mode output')
    (PUBLIC/'figure_revision_verification.json').write_text(json.dumps(public,indent=2));print(json.dumps(public,indent=2))


if __name__=='__main__':main()


