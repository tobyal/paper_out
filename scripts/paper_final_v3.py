"""Focused V4.2 paper-figure update from frozen outputs; no algorithm runs."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Rectangle
from matplotlib.ticker import MaxNLocator, ScalarFormatter
from PIL import Image

import final_paper_diagrams as old
from final_paper_diagrams import box, arrow, BLUE, ORANGE, GREEN, GRAY, INK, LIGHT, TEAL
from industrial_cppflow.geometry import tool_poses, angular_distance
from paper_final_v2_data import ROOT, sha, load_assigned_references

PUBLIC = ROOT/'results/paper_final_v3'
PRIVATE = ROOT/'results/paper_final_v3_private'
BASE = ROOT/'results/paper_final_v2'
BASE_PRIVATE = ROOT/'results/paper_final_v2_private'
SOURCES = {}; COPIED = []; FIGURES = {}; DETAILS = {}


def source(path):
    p = Path(path)
    if not p.is_absolute(): p = ROOT/p
    SOURCES[p.relative_to(ROOT).as_posix()] = sha(p)
    return p


def read(path): return json.loads(source(path).read_text(encoding='utf-8'))


def npz(path):
    with np.load(source(path)) as data: return {k: data[k].copy() for k in data.files}


def rows(path):
    with source(path).open(encoding='utf-8-sig', newline='') as f: return list(csv.DictReader(f))


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')


def table(name, records, private=False):
    p = (PRIVATE if private else PUBLIC)/(name+'.csv')
    with p.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(records[0]), lineterminator='\n')
        w.writeheader(); w.writerows(records)


def save(fig, name, private=False):
    base = PRIVATE if private else PUBLIC
    FIGURES[name] = dict(size_mm=(fig.get_size_inches()*25.4).tolist(), private=private, action='updated')
    for ext in ['pdf', 'svg', 'png']:
        file = base/(name+'.'+ext); fig.savefig(file, dpi=600)
        if ext == 'svg': file.write_text('\n'.join(s.rstrip() for s in file.read_text().splitlines())+'\n')
    plt.close(fig)


def copy_group(name, source_dir, private, size):
    dest = PRIVATE if private else PUBLIC
    for ext in ['pdf', 'svg', 'png']:
        src = source(source_dir/(name+'.'+ext)); target = dest/src.name
        shutil.copy2(src, target); assert sha(src) == sha(target)
        COPIED.append(dict(source=src.relative_to(ROOT).as_posix(), target=target.relative_to(ROOT).as_posix(), sha256=sha(src)))
    FIGURES[name] = dict(size_mm=list(size), private=private, action='byte-identical reuse')


def reuse_frames(directory, name):
    manifest = read(directory/'render_manifest.json'); assert manifest['status'] == 'PASSED'
    dest = PRIVATE/'reused_frames'/name; dest.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source(directory/'render_manifest.json'), dest/'render_manifest.json')
    for f in manifest['frames']:
        assert sha(source(directory/f['image'])) == f['image_sha256']
        shutil.copy2(directory/f['image'], dest/f['image'])
    return {f['key']: f for f in manifest['frames']}, dest


def framework():
    # Preserve the V2 top and fast-mode boxes; change only mesh branch and verification.
    fig, ax = plt.subplots(figsize=(175/25.4,230/25.4))
    ax.set(xlim=(0,1),ylim=(-.36,1.20)); ax.axis('off')
    ax.text(.5,1.174,'Single-robot Cartesian path planning: 1P + 6R',ha='center',weight='bold',fontsize=10)
    box(ax,.10,1.082,.80,.063,'Assigned RAPID TCP path + nominal frames + ABB model / joint bounds',face=LIGHT,size=8.2)
    arrow(ax,(.5,1.082),(.5,1.061))
    box(ax,.18,.987,.64,.070,'Reference-path discretization: 5 mm / 2 deg\nLinear position interpolation + quaternion SLERP',size=8.3)
    arrow(ax,(.5,.987),(.5,.964))
    box(ax,.18,.890,.64,.070,'Nominal frame preparation: TCP references → flange targets\nOne assigned task; fixed nominal tool transform',size=8.1)
    arrow(ax,(.5,.890),(.5,.863))
    box(ax,.18,.794,.64,.065,'IKFlow sampling: K approximate joint paths\nEach latent code is shared along its candidate path',face=LIGHT,edge=BLUE)
    ax.add_patch(FancyBboxPatch((.016,.075),.463,.587,boxstyle='round,pad=.006',facecolor='#F5F8FB',edgecolor='#C5D3E0',lw=.8,zorder=0))
    ax.add_patch(FancyBboxPatch((.521,-.155),.463,.817,boxstyle='round,pad=.006',facecolor='#F3F8F6',edgecolor='#C3D7CD',lw=.8,zorder=0))
    ax.text(.247,.637,'A  Fast kinematic mode',ha='center',weight='bold',fontsize=9)
    ax.text(.752,.637,'B  Mesh-constrained mode',ha='center',weight='bold',fontsize=9)
    arrow(ax,(.30,.794),(.247,.657),color=BLUE); arrow(ax,(.70,.794),(.752,.657),color=GREEN)
    ax.text(.5,.723,'Two separately evaluated modes',ha='center',fontsize=8,color=GRAY)
    arrow(ax,(.247,.615),(.247,.598),color=BLUE)
    box(ax,.065,.523,.365,.075,'Dynamic programming (DP)\nPhysical joint differences',size=8.5)
    arrow(ax,(.247,.523),(.247,.494),color=BLUE)
    ax.text(.247,.477,'Contribution 1',ha='center',color=BLUE,weight='bold',fontsize=8.3)
    box(ax,.065,.325,.365,.137,'TCP bounded-scale optimization\nSO(3) pose residual · joint scaling\nBounded updates · backtracking\nAlternating pose / path-difference LM',face='#E5EEF6',edge=BLUE,size=8.15)
    arrow(ax,(.247,.325),(.247,.295),color=BLUE)
    box(ax,.065,.222,.365,.073,'Acceptance\nTCP pose + joint limits + MJAC',size=8.3)
    arrow(ax,(.247,.222),(.247,.193),color=BLUE)
    box(ax,.065,.112,.365,.080,'Kinematically valid joint path\nor recorded failure / timeout',edge=BLUE,size=8.3)
    ax.plot([.065,.036,.036,.15],[.258,.258,.827,.827],color=BLUE,ls='--',lw=.8)
    arrow(ax,(.15,.827),(.18,.827),color=BLUE,ls='--')
    ax.text(.046,.405,'Failure: add candidates within budget',rotation=90,ha='center',va='center',fontsize=7.2,color=BLUE)
    arrow(ax,(.752,.615),(.752,.598),color=GREEN)
    box(ax,.570,.503,.365,.095,'Original mesh-feedback planning\nTCP refinement → source-node mask\nDP + conventional TCP LM',size=8.0)
    arrow(ax,(.752,.503),(.752,.478),color=GREEN)
    box(ax,.570,.398,.365,.080,'Saved paths + refined candidate pools\nV4.2 reuses these frozen outputs\n(no new IKFlow sampling)',face=LIGHT,size=7.9)
    arrow(ax,(.752,.398),(.752,.373),color=GREEN)
    box(ax,.570,.268,.365,.105,'Source + display (LOD) mesh checks\n20 mm nominal environment gap\nNonadjacent self separation\nAccept old path or select for repair',face='#E6F0EA',edge=GREEN,size=7.8)
    arrow(ax,(.752,.268),(.752,.244),color=GREEN)
    box(ax,.570,.149,.365,.095,'Necessary repair from saved K64 pool\nClearance mask → DP; TCP LM if needed\nPose / limits / MJAC rechecked',face='#E6F0EA',edge=GREEN,size=7.6)
    arrow(ax,(.752,.149),(.752,.125),color=GREEN)
    box(ax,.570,.030,.365,.095,'Adaptive linear-q interval acceptance\nPoint-motion bound + threshold query\nSubdivide; reject unresolved / timeout',size=7.8)
    # Passing stored paths bypass candidate repair; all require the interval check.
    ax.plot([.935,.962,.962,.935],[.319,.319,.077,.077],color=GREEN,ls='--',lw=.8)
    arrow(ax,(.962,.077),(.935,.077),color=GREEN,ls='--')
    ax.text(.974,.202,'Reuse passing q',rotation=90,ha='center',va='center',fontsize=7.0,color=GREEN)
    arrow(ax,(.752,.030),(.752,.006),color=GREEN)
    box(ax,.570,-.100,.365,.106,'Independent geometry review\nFCL source / LOD interval bounds\nBidirectional component inclusion\nResolve ambiguity or record failure',face='#E6F0EA',edge=GREEN,size=7.7)
    ax.text(.752,-.132,'Final nominal geometric acceptance',ha='center',fontsize=7.9)
    ax.text(.247,-.035,'V4.2 evidence: 33 tasks × 2 methods\n4 necessary Flow repairs; all passed at DP\nNo bounded-LM / mesh joint benchmark',ha='center',va='center',fontsize=7.9,color=GRAY,linespacing=1.5)
    ax.plot([.752,.752,.5],[ -.155,-.190,-.190],color=GREEN,lw=.9)
    arrow(ax,(.5,-.190),(.5,-.212),color=GREEN)
    box(ax,.12,-.310,.76,.094,'Representative accepted paths: Isaac Sim validation\nSaved q → densification → same-input FCL / inclusion + replay\nIndependent USD TCP poses versus reference',face=LIGHT,edge=GREEN,size=8.0)
    ax.text(.5,-.342,'Nominal main-chain / body geometry; 20 mm is not a field safety margin.',ha='center',fontsize=7.7)
    fig.subplots_adjust(left=.018,right=.982,bottom=.012,top=.995)
    save(fig,'M3_planning_framework')


def clearance():
    sensitivity=rows('results/aggregate/v42/clearance_sensitivity.csv')
    repairs=rows('results/aggregate/v42/necessary_repairs.csv')
    selection=rows('results/aggregate/v42/final_selection.csv')
    assert len(selection)==66 and sum(r['final_20mm_accepted']=='True' for r in selection if r['method']=='flow')==31
    for n in ['clearance_sensitivity','necessary_repairs','final_selection']:
        shutil.copy2(source(f'results/aggregate/v42/{n}.csv'),PUBLIC/('E4_v42_'+n+'.csv'))
    fig,axes=plt.subplots(1,2,figsize=(175/25.4,91/25.4))
    ax=axes[0]
    for method,color,marker,ls,label in [('numeric',ORANGE,'s','--','Numeric saved'),('flow',BLUE,'o','-','Gen. saved')]:
        r=[r for r in sensitivity if r['method']==method]
        ax.plot([float(x['nominal_margin_mm']) for x in r],[int(x['accepted']) for x in r],color=color,marker=marker,ls=ls,
                ms=6 if method=='numeric' else 3.5,mfc='white' if method=='numeric' else color,lw=1.1,label=label)
    ax.scatter([20],[31],marker='*',s=110,c=GREEN,edgecolors='white',linewidths=.6,zorder=5,label='Gen. repaired at 20 mm')
    ax.annotate('',xy=(20,30.5),xytext=(20,27.5),arrowprops=dict(arrowstyle='->',color=GREEN,lw=1.2))
    ax.text(18.5,28.9,'4 repairs',ha='right',color=GREEN,fontsize=7.7)
    ax.text(19.2,26.0,'27/33',ha='right',color=BLUE,fontsize=8)
    ax.text(.4,32.1,'31/33',fontsize=8,color=INK)
    ax.set(xlim=(-.7,21.5),ylim=(0,34),xticks=[0,5,10,20],yticks=[0,10,20,30],xlabel='Nominal environment gap (mm)',ylabel='Accepted paths / 33',title='(a) Saved-path sensitivity')
    ax.grid(alpha=.17);ax.legend(loc='lower left',fontsize=7.0,frameon=False,handlelength=1.7)
    ax=axes[1];x=np.arange(4)
    before=np.array([float(r['old_source_min_mm']) for r in repairs]);after=np.array([float(r['new_source_min_mm']) for r in repairs])
    ax.bar(x-.18,before,.34,color=ORANGE,label='Before repair',hatch='//',edgecolor='white',lw=.5)
    ax.bar(x+.18,after,.34,color=BLUE,label='V4.2 repaired')
    ax.scatter(x+.18,[float(r['new_interval_lower_mm']) for r in repairs],marker='_',s=100,c='white',linewidths=1.3,zorder=3)
    ax.axhline(20,color=GRAY,ls=':',lw=1);ax.text(3.55,22,'20 mm',ha='right',fontsize=7,color=GRAY)
    for i,(a,b) in enumerate(zip(before,after)):
        ax.text(i-.18,a+5,f'{a:.1f}',ha='center',fontsize=6.6,color=ORANGE)
        ax.text(i+.18,b+5,f'{b:.1f}',ha='center',fontsize=7,color=BLUE)
    ax.set(xticks=x,xticklabels=[r['key'].replace('flow_','').replace('_','\n') for r in repairs],ylim=(0,330),ylabel='Minimum sampled source distance (mm)',title='(b) Four necessary repairs')
    ax.tick_params(axis='x',labelsize=7);ax.grid(axis='y',alpha=.17);ax.set_axisbelow(True)
    ax.legend(loc='upper right',frameon=False,fontsize=7.1)
    fig.text(.5,.025,'White marks: conservative interval lower bounds on repaired paths; sampled minima are not continuous minima.',ha='center',fontsize=6.9,color=GRAY)
    fig.subplots_adjust(left=.085,right=.985,top=.88,bottom=.24,wspace=.36)
    save(fig,'E4_03_clearance_sensitivity')


def image_panel(ax,frame,directory,title,gap=None):
    assert sha(source(directory/frame['image']))==frame['image_sha256']
    ax.imshow(Image.open(directory/frame['image']));ax.set(xlim=(0,1800),ylim=(1200,0));ax.axis('off')
    ax.set_title(title,loc='left',fontsize=8.1,pad=4)
    if gap is not None:
        text='Surface intersection · link 4' if gap==0 else f'Displayed-node gap: {gap:.2f} mm'
        ax.text(.02,.025,text,transform=ax.transAxes,fontsize=7.1,color=old.RED if gap==0 else INK,
                bbox=dict(fc='white',ec='none',alpha=.92,pad=1.5))


def mechanism(original,orig_dir,opposite,opp_dir):
    audit=read('results/paper_collision_audit/audit_summary.json')
    selected={r['configuration']:r for r in audit['published_configuration_summary']}
    fig=plt.figure(figsize=(175/25.4,170/25.4));gs=fig.add_gridspec(4,2,height_ratios=[1,.38,1,.38],left=.015,right=.985,bottom=.075,top=.94,hspace=.36,wspace=.035)
    for row,(task,n,version) in enumerate([('R12_W005',174,'V3'),('R22_W024',131,'V4.1')]):
        for col,variant in enumerate(['mesh_off','mesh_on']):
            key=task+'_'+variant;f=original[key];other=opposite[key]
            assert f['q_sha256']==other['q_sha256'] and f['sample_index']==other['sample_index']
            title=f'({chr(97+2*row+col)}) {task} · '+('mesh-off' if col==0 else 'original mesh-on')+f'\n{version}; intersecting nodes: {n if col==0 else 0}/{n}'
            image_panel(fig.add_subplot(gs[row*2,col]),f,orig_dir,title,selected[key]['source_surface_distance_mm'])
            ax=fig.add_subplot(gs[row*2+1,col]);image_panel(ax,other,opp_dir,'Opposite-view detail · same saved node')
            # A fixed identical crop within each old off/on pair; no pixels edited.
            ax.set(xlim=(560,1350),ylim=(850,330))
            ax.title.set_fontsize(7)
    fig.text(.02,.040,'Red link 4: independently detected intersection. Two views distinguish contact from projection overlap.',fontsize=7.0)
    fig.text(.02,.018,'R12 node 88/174; R22 node 66/131. Original node-level comparison; V4.2 repair is shown in E4-4.',fontsize=7.0,color=GRAY)
    save(fig,'E4_02_mesh_configuration_cases',True)


def paired_configs(lookup,directory):
    fig=plt.figure(figsize=(175/25.4,170/25.4));gs=fig.add_gridspec(4,2,height_ratios=[1,.38,1,.38],left=.015,right=.985,bottom=.085,top=.94,hspace=.36,wspace=.035)
    DETAILS['configuration_pairs']=[]
    for row,task in enumerate(['R12_W002','R22_W024']):
        a,b=[lookup[task+'_'+v] for v in ['V41','V42']]
        for field in ['camera_eye','camera_center','sample_index']: assert a[field]==b[field]
        da,db=npz(a['source_npz']),npz(b['source_npz'])
        for field in ['target','T_C_B0','T_C_O','T_F_TCP']:assert np.array_equal(da[field],db[field])
        for col,f in enumerate([a,b]):
            assert sha(source(f['source_npz']))==f['source_npz_sha256']
            assert hashlib.sha256([da,db][col]['q'][f['sample_index']].tobytes()).hexdigest()==f['q_sha256']
            title=f'({chr(97+row*2+col)}) {task} · '+('V4.1 saved' if col==0 else 'V4.2 repaired')+f'\nSame reference node {f["sample_index"]+1}/{f["sample_count"]}'
            ax=fig.add_subplot(gs[row*2,col]);image_panel(ax,f,directory,title,f['source_surface_distance_mm'])
            crop=(650,1200,850,450) if row==0 else (650,1250,870,470)
            x0,x1,y1,y0=crop;ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,edgecolor=GREEN,lw=.8))
            ax=fig.add_subplot(gs[row*2+1,col]);image_panel(ax,f,directory,'Same-camera crop of marked region')
            ax.set(xlim=(x0,x1),ylim=(y1,y0));ax.title.set_fontsize(7)
        DETAILS['configuration_pairs'].append(dict(task=task,old_key=a['key'],new_key=b['key'],old_node_gap_mm=a['source_surface_distance_mm'],new_node_gap_mm=b['source_surface_distance_mm'],same_camera=True,same_reference_node=True))
    fig.text(.02,.045,'All four configurations are surface-separated; old paths fail the new 20 mm nominal requirement.',fontsize=7.1)
    fig.text(.02,.021,'Same car, TCP target, node and camera within each pair. Node gaps differ from whole-path minima.',fontsize=7.1,color=GRAY)
    save(fig,'E4_04_clearance_configuration_cases',True)


def sequence(r11,r11_dir,r22,r22_dir):
    selected={r['configuration']:r for r in read('results/paper_collision_audit/audit_summary.json')['published_configuration_summary']}
    fig,axes=plt.subplots(2,3,figsize=(175/25.4,104/25.4))
    for row,(task,lookup,directory,version,n) in enumerate([('R11_W002',r11,r11_dir,'V4.1 reused',418),('R22_W024',r22,r22_dir,'V4.2 repaired',144)]):
        for col,phase in enumerate(['start','middle','end']):
            f=lookup[task+'_'+phase];assert f['sample_count']==n
            gap=selected[f['key']]['source_surface_distance_mm'] if row==0 else f['source_surface_distance_mm']
            title=f'({chr(97+3*row+col)}) {task}\n{version} · {f["sample_index"]+1}/{n}'
            image_panel(axes[row,col],f,directory,title,gap)
    fig.text(.02,.046,'Start / middle / end of verified saved commands; a fixed camera within each row.',fontsize=7.4)
    fig.text(.02,.021,'Car: unchanged display LOD. Gaps: source meshes. Gray offset guide is not a physical tool.',fontsize=7.2,color=GRAY)
    fig.subplots_adjust(left=.01,right=.99,bottom=.105,top=.91,wspace=.035,hspace=.29)
    save(fig,'E5_01_isaac_motion',True)


def simulation_data():
    summary=rows('results/aggregate/v42/simulation_results.csv');curves=[]
    for s in summary:
        task=s['key'].replace('flow_','');base=ROOT/'results/v42/validation'/s['key']
        ref=npz(base/'dense/reference.npz');measured=npz(base/'isaac/measurements.npz')
        assert sha(base/'dense/reference.npz')==s['reference_sha256'] and sha(base/'isaac/measurements.npz')==s['measurement_sha256']
        assert np.array_equal(ref['q'],measured['q']) and np.array_equal(ref['poses'],measured['reference'])
        assert s['passed']=='True'
        actual=tool_poses(measured['actual'],ref['T_F_TCP']);target=ref['nominal_tcp_target']
        pos=np.linalg.norm(actual[:,:3]-target[:,:3],axis=1)*1000;rot=np.rad2deg(angular_distance(actual[:,3:],target[:,3:]))
        assert len(pos)==int(s['dense_states'])
        assert np.isclose(pos.max(),float(s['tcp_position_max_mm']),atol=1e-10,rtol=0)
        assert np.isclose(rot.max(),float(s['tcp_rotation_max_deg']),atol=1e-10,rtol=0)
        curves.append((task,pos,rot))
        table('E5_'+task+'_scalar_errors',[dict(dense_index=i,normalized_index=i/(len(pos)-1),position_error_mm=float(p),rotation_error_deg=float(r)) for i,(p,r) in enumerate(zip(pos,rot))])
    assert sum(len(p) for _,p,_ in curves)==238
    table('E5_simulation_checks',[dict(task_id=t,version='V4.2',dense_states=len(p),position_max_mm=float(p.max()),rotation_max_deg=float(r.max()),position_zero_values=int(sum(p==0)),rotation_zero_values=int(sum(r==0))) for t,p,r in curves])
    DETAILS['new_simulations']=read('results/aggregate/v42/summary.json')['simulations']
    fig,axes=plt.subplots(1,2,figsize=(175/25.4,84/25.4))
    for (task,p,r),color,ls in zip(curves,[ORANGE,GREEN,BLUE,'#8A6799'],['--',':','-','-.']):
        x=np.arange(len(p))/(len(p)-1)
        for ax,y in zip(axes,[p,r]):ax.plot(x,np.maximum(y,1e-8),color=color,ls=ls,lw=1,label=task+' (V4.2)')
    for ax in axes:
        ax.set_yscale('log');ax.axhline(.1,color='black',ls='--',lw=.8);ax.text(.98,.1,'0.1 limit',ha='right',va='bottom',fontsize=7)
        ax.set(xlim=(0,1),xlabel='Normalized dense sample index');ax.set_ylim(top=.18);ax.grid(axis='y',which='major',alpha=.2,lw=.5)
    axes[0].set(ylabel='TCP position error (mm)',title='(a) Position');axes[1].set(ylabel='TCP rotation error (deg)',title='(b) Orientation')
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.53,1.01))
    fig.subplots_adjust(left=.105,right=.985,bottom=.18,top=.76,wspace=.29)
    save(fig,'E5_02_isaac_errors')


def tcp_paths():
    fig=plt.figure(figsize=(175/25.4,91/25.4))
    for j,(task,base,version) in enumerate([('R11_W002','results/v4/validation/R11_W002','V4.1'),('R22_W024','results/v42/validation/flow_R22_W024','V4.2')]):
        ref=npz(base+'/dense/reference.npz');measured=npz(base+'/isaac/measurements.npz')
        assert np.array_equal(ref['q'],measured['q']) and np.array_equal(ref['poses'],measured['reference'])
        target=ref['nominal_tcp_target'];actual=tool_poses(measured['actual'],ref['T_F_TCP'])
        t=(target[:,:3]-target[0,:3])*1000;a=(actual[:,:3]-target[0,:3])*1000
        ax=fig.add_subplot(1,2,j+1,projection='3d')
        ax.plot(*t.T,color=GRAY,lw=1.8,label='Reference TCP');ax.plot(*a.T,color=BLUE,lw=1,ls='--',label='Isaac TCP')
        for i,marker,label in [(0,'o','Start'),(len(t)//2,'^','Middle'),(len(t)-1,'s','End')]:
            ax.scatter(*t[i],s=17,marker=marker,color=BLUE,edgecolor='white',linewidth=.4,label=label)
        ax.set_title(f'({chr(97+j)}) {task} · {version}',loc='left',pad=5,fontsize=8.3)
        ax.set(xlabel='Delta x (mm)',ylabel='Delta y (mm)',zlabel='Delta z (mm)')
        limit=max(float(np.ptp(t,axis=0).max()),1)*.58;center=(t.max(0)+t.min(0))/2
        ax.set_xlim(center[0]-limit,center[0]+limit);ax.set_ylim(center[1]-limit,center[1]+limit);ax.set_zlim(center[2]-limit,center[2]+limit)
        ax.set_box_aspect((1,1,1));ax.view_init(elev=24,azim=-58)
        for axis in [ax.xaxis,ax.yaxis,ax.zaxis]:axis.set_major_locator(MaxNLocator(nbins=4,prune='both'))
        ax.tick_params(labelsize=7,pad=0);ax.xaxis.labelpad=2;ax.yaxis.labelpad=2;ax.zaxis.labelpad=2
        table('E5_03_'+task+'_tcp_values',[dict(index=i,**{f'{label}_{axis}_mm':float(data[i,k]) for label,data in [('reference',t),('isaac',a)] for k,axis in enumerate('xyz')}) for i in range(len(t))],True)
    fig.legend(*ax.get_legend_handles_labels(),loc='upper center',ncol=5,frameon=False,bbox_to_anchor=(.5,1.005),columnspacing=1,fontsize=7.5)
    fig.text(.04,.035,'Nominal B0 axes; origin at each reference start. Equal spatial scales within each panel.',fontsize=7.2)
    fig.subplots_adjust(left=.025,right=.965,bottom=.14,top=.86,wspace=.12)
    save(fig,'E5_03_tcp_paths_optional',True)


def joint_comparison():
    old_path='results/v4/cross_station_flow/R22_W024/mesh_on/path.npz'
    new_path='results/v42/replan20_fast/flow_R22_W024/path.npz'
    before=npz(old_path);after=npz(new_path)
    assert np.array_equal(before['target'],after['target']) and before['q'].shape==after['q'].shape==(131,7)
    fig=plt.figure(figsize=(175/25.4,145/25.4));gs=fig.add_gridspec(3,3,height_ratios=[.9,1,1],left=.10,right=.98,bottom=.11,top=.84,hspace=.70,wspace=.52)
    axes=[fig.add_subplot(gs[0,:])]+[fig.add_subplot(gs[1+i//3,i%3]) for i in range(6)]
    for version,data,color,ls in [('V4.1',before,ORANGE,'--'),('V4.2',after,BLUE,'-')]:
        q=data['q'];x=np.arange(len(q))/(len(q)-1);values=np.c_[q[:,0]*1000,np.rad2deg(q[:,1:])]
        for j,ax in enumerate(axes):
            ax.plot(x,values[:,j],color=color,ls=ls,lw=1.1,label=version)
            ax.set_xlim(0,1);ax.set_xticks([0,.5,1]);ax.yaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_formatter(ScalarFormatter(useOffset=False))
            ax.set_title('(a) J0: linear slide' if j==0 else f'({chr(97+j)}) J{j}: rotary joint',loc='left',fontsize=8.3,pad=4)
            ax.set_ylabel('d (mm)' if j==0 else f'q{j} (deg)',fontsize=8.2);ax.grid(alpha=.17);ax.tick_params(labelsize=7.5)
        table('E5_04b_R22_'+version.replace('.','')+'_joint_values',[dict(index=i,normalized_index=float(x[i]),d_mm=float(v[0]),**{f'q{j}_deg':float(v[j]) for j in range(1,7)}) for i,v in enumerate(values)],True)
    fig.text(.5,.965,'R22_W024 · clearance repair of the same 131 reference nodes',ha='center',weight='bold',fontsize=9)
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.5,.935))
    fig.text(.5,.045,'Normalized original-path index; absolute joint coordinates, no smoothing or time parameterization.',ha='center',fontsize=7.5)
    save(fig,'E5_04b_R22_joint_comparison_optional',True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--render-dir',type=Path,required=True);a=p.parse_args()
    PUBLIC.mkdir(parents=True,exist_ok=True);PRIVATE.mkdir(parents=True,exist_ok=True)
    for name,priv,size in [('M2_seven_dof_frames',True,(175,124)),('E2_01_budget_success',False,(175,72)),('E2_02_paired_runtime',False,(85,105)),('E3_01_optimization_ablation',False,(175,75)),('E3_02_W004_optimization_trace',False,(175,150)),('E4_01_mesh_performance',False,(175,83)),('E5_04_joint_path_optional',True,(175,137))]:
        copy_group(name,BASE_PRIVATE if priv else BASE,priv,size)
    copy_group('M1_station_single_robot_path',ROOT/'results/paper_collision_audit_private/revised_figures',True,(175,165))
    for file in sorted(BASE.glob('*.csv')):
        if not file.name.startswith('E5_'):shutil.copy2(source(file),PUBLIC/file.name)
    shutil.copy2(source(BASE_PRIVATE/'E5_04_joint_path_values.csv'),PRIVATE/'E5_04_joint_path_values.csv')
    _,paths=load_assigned_references();assert paths['counts']=={'R11':57,'R12':24,'R21':57,'R22':24}
    SOURCES.update(paths['sources']);DETAILS['assigned_reference_path_counts']=paths['counts']
    original,orig_dir=reuse_frames(BASE_PRIVATE/'reused_nodes','original')
    opposite,opp_dir=reuse_frames(ROOT/'results/paper_collision_audit_private/views_opposite','opposite')
    paired,pair_dir=reuse_frames(ROOT/'results/v42/render_compare','v42_comparison')
    new=read(a.render_dir/'render_manifest.json');assert new['status']=='PASSED'
    DETAILS['new_render_directory']=a.render_dir.resolve().relative_to(ROOT).as_posix()
    new_lookup={f['key']:f for f in new['frames']}
    framework();clearance();mechanism(original,orig_dir,opposite,opp_dir);paired_configs(paired,pair_dir)
    sequence(opposite,opp_dir,new_lookup,a.render_dir);simulation_data();tcp_paths();joint_comparison()
    for path in ['scripts/paper_final_v2.py','scripts/paper_final_v2_data.py','scripts/final_paper_diagrams.py','scripts/final_paper_experiments.py','scripts/v42_replan.py','scripts/v42_common.py','scripts/v42_audit.py','scripts/v42_containment.py','scripts/v42_resolve_containment.py','scripts/prepare_dense_replay.py','scripts/isaac_validate_robot.py','src/industrial_cppflow/clearance_scene.py','src/industrial_cppflow/upstream_adapter.py','src/industrial_cppflow/stable_lm.py','src/industrial_cppflow/tcp_optimization.py']:
        source(path)
    write(PRIVATE/'figure_sources.json',dict(status='PASSED',script_sha256=sha(__file__),sources=SOURCES,copied=COPIED,figures=FIGURES,details=DETAILS))
    print(json.dumps(dict(status='PASSED',groups=len(FIGURES),copied_formats=len(COPIED),source_files=len(SOURCES)),indent=2))


if __name__=='__main__':main()
