"""Freeze eight submission figures and five tables using saved evidence only.

Run in the existing planning environment. No training, planning, rendering of
new robot states, or physics replay. All CAD panels use existing saved images.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import FancyBboxPatch
from matplotlib.ticker import LogLocator, NullFormatter
from PIL import Image
import paper_final_v2 as v2
import paper_final_v3 as v3
import final_paper_diagrams as old
from paper_final_v2_data import load_assigned_references
from paper_figures import BLUE, ORANGE, GREEN, GRAY, METHODS, good

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'results/paper_submission_8fig'
PRIVATE = ROOT/'results/paper_submission_8fig_private'
BASE = ROOT/'results/paper_final_v3'
BASE_PRIVATE = ROOT/'results/paper_final_v3_private'
SOURCES = {}; FIGURES = {}; TABLES = {}; CHECKS = {}
NAMES = ['industrial_scene_robot', 'planning_framework', 'budget_success',
         'optimization_ablation', 'difficult_path_optimization',
         'clearance_sensitivity_repair', 'mesh_clearance_configuration', 'isaac_motion']
TITLES = ['工业场景与七自由度机器人模型','融合工业约束的生成式路径规划框架',
          '计算预算与累计规划成功率','TCP 有界尺度优化消融','困难工艺路径的优化过程',
          '几何间距敏感性及必要修正','几何间距约束下的机器人构型优化对比','Isaac Sim 工业机器人运动序列']
SECTIONS = ['2.1–2.2','3.1','4.2','4.3','4.3','4.4','4.4','4.5']
ORIGINS = ['M1(a,b) + M2(a)','M3','E2-1','E3-1','E3-2','E4-3','E4-4','E5-1']

def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def source(p):
    p=Path(p);p=p if p.is_absolute() else ROOT/p
    SOURCES[p.relative_to(ROOT).as_posix()]=sha(p)
    return p
def read(p): return json.loads(source(p).read_text(encoding='utf-8-sig'))
def rows(p):
    with source(p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def write(p,d): p.write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def name(i):return f'Fig{i:02d}_{NAMES[i-1]}'
def save(fig,i,private=False,action='recomposed'):
    base=PRIVATE if private else OUT
    FIGURES[str(i)]=dict(name=name(i),title=TITLES[i-1],section=SECTIONS[i-1],origin=ORIGINS[i-1],
        private=private,size_mm=(fig.get_size_inches()*25.4).tolist(),action=action)
    for ext in ['pdf','svg','png']:
        fig.savefig(base/(name(i)+'.'+ext),dpi=600)
    plt.close(fig)
def copy(i,stem,private=False):
    base=BASE_PRIVATE if private else BASE; dest=PRIVATE if private else OUT
    old_spec=v3.read(BASE_PRIVATE/'figure_sources.json')['figures'][stem]
    FIGURES[str(i)]=dict(name=name(i),title=TITLES[i-1],section=SECTIONS[i-1],origin=ORIGINS[i-1],
        private=private,size_mm=old_spec['size_mm'],action='byte-identical reuse')
    for ext in ['pdf','svg','png']:
        src=source(base/(stem+'.'+ext));dst=dest/(name(i)+'.'+ext)
        shutil.copy2(src,dst);assert sha(src)==sha(dst)
def frames(p):
    d=read(p/'render_manifest.json');assert d['status']=='PASSED'
    return {f['key']:f for f in d['frames']}
def check_frame(f,directory):
    assert sha(source(directory/f['image']))==f['image_sha256']
    assert sha(source(f['source_npz']))==f['source_npz_sha256']
    with np.load(ROOT/f['source_npz']) as data:
        assert sha(source(f['source_scene']))==f['source_scene_sha256']
        assert hashlib.sha256(data['q'][f['sample_index']].tobytes()).hexdigest()==f['q_sha256']

def scene():
    directory=BASE_PRIVATE/'reused_frames/original'; lookup=frames(directory)
    f=lookup['R11_W002_kinematics'];check_frame(f,directory)
    captured=[];previous=old.fp.save
    old.fp.save=lambda fig,*args,**kwargs: captured.append(fig)
    try: metadata=old.kinematics_figure(lookup,directory)
    finally:old.fp.save=previous
    fig=captured[0];fig.set_size_inches(175/25.4,145/25.4)
    for a in fig.axes[1:]:a.remove()
    for t in list(fig.texts):t.remove()
    ax=fig.axes[0];ax.set_position([.51,.065,.475,.385]);ax.set_title('(c) ABB 6R + nominal slide axis',loc='left',fontsize=8.3,pad=6)
    curves,audit=load_assigned_references();SOURCES.update(audit['sources'])
    scene_dir=ROOT/'results/paper_final_v2_private/scene_b';fl=frames(scene_dir)
    for f in fl.values():assert sha(source(scene_dir/f['image']))==f['image_sha256']
    ax=fig.add_axes([.025,.485,.95,.44]);v2.assigned_panel(ax,fl['oblique'],scene_dir,curves,'(a) Assigned reference TCP paths in the common body frame')
    ax=fig.add_axes([.025,.065,.455,.385]);v2.assigned_panel(ax,fl['top'],scene_dir,curves,'(b) Top view of the same paths')
    handles=[Line2D([0],[0],color=v2.ROBOT_COLORS[r],ls=v2.ROBOT_STYLES[r],lw=1.5,label=f'{r}: {v2.EXPECTED[r]} paths') for r in v2.EXPECTED]
    fig.legend(handles=handles,loc='upper center',bbox_to_anchor=(.5,1.0),ncol=4,frameon=False,fontsize=8,columnspacing=1.2)
    fig.text(.025,.023,'162 input paths; independent single-robot planning. J0 / TCP guides are nominal annotations.',fontsize=7.4,color=GRAY)
    CHECKS['scene']=dict(counts=audit['counts'],paths=162,kinematics=metadata,new_CAD_renders=0)
    save(fig,1,True)

def framework():
    fig,ax=plt.subplots(figsize=(175/25.4,157/25.4));ax.axis('off');ax.set(xlim=(0,1),ylim=(0,1))
    b=old.box;arrow=old.arrow
    b(ax,.10,.944,.80,.048,'Assigned TCP path + nominal 1P+6R model + joint limits',face=old.LIGHT,size=8.2)
    arrow(ax,(.5,.944),(.5,.927))
    b(ax,.16,.866,.68,.059,'Path discretization and TCP-to-flange conversion\nIKFlow candidates with path-shared latent codes',face=old.LIGHT,size=8.1)
    for x,c in [(.245,BLUE),(.752,GREEN)]:arrow(ax,(.5,.866),(x,.824),color=c)
    for x,w,c in [(.012,.465,'#F5F8FB'),(.522,.465,'#F3F8F6')]:
        ax.add_patch(FancyBboxPatch((x,.068),w,.756,boxstyle='round,pad=.003',fc=c,ec='#CFD8DC',lw=.7,zorder=0))
    ax.text(.245,.805,'A  Fast kinematic mode',ha='center',fontsize=8.5,weight='bold')
    ax.text(.245,.754,'Contribution 1\nBounded-scale TCP optimization',ha='center',va='center',fontsize=8.0,color=BLUE,weight='bold',linespacing=1.4)
    ax.text(.752,.805,'B  Mesh-constrained mode',ha='center',fontsize=8.5,weight='bold')
    ax.text(.752,.754,'Contribution 2\nClearance-aware mesh planning\nand interval validation',ha='center',va='center',fontsize=8.0,color=GREEN,weight='bold',linespacing=1.25)
    b(ax,.067,.620,.356,.068,'DP: continuous candidate selection\nPhysical joint-difference cost',size=7.9)
    arrow(ax,(.245,.620),(.245,.586),color=BLUE)
    b(ax,.067,.467,.356,.116,'TCP pose residual and Jacobian\nScaled LM + bounded update\nPer-state backtracking\nAlternating pose / path-difference steps',face='#E5EEF6',edge=BLUE,size=7.9)
    arrow(ax,(.245,.467),(.245,.430),color=BLUE)
    b(ax,.067,.354,.356,.072,'Kinematic acceptance\nPose + limits + adjacent changes',size=7.9)
    arrow(ax,(.245,.354),(.245,.316),color=BLUE)
    b(ax,.067,.250,.356,.062,'Accepted kinematic joint path',edge=BLUE,size=7.9)
    ax.text(.27,.333,'pass',fontsize=7,color=BLUE)
    ax.plot([.067,.037,.037,.16],[.390,.390,.897,.897],color=BLUE,ls='--',lw=.8)
    arrow(ax,(.037,.897),(.16,.897),color=BLUE,ls='--')
    ax.text(.025,.55,'Fail: augment within budget',rotation=90,ha='center',va='center',fontsize=6.9,color=BLUE)
    b(ax,.067,.103,.356,.073,'Unresolved / timeout: record failure\nNo simulation release',face='#F7F1F0',edge=ORANGE,size=7.5)
    ax.text(.245,.208,'Separately evaluated configurations',ha='center',fontsize=7.1,color=GRAY)
    b(ax,.560,.630,.382,.070,'Conventional TCP refinement + mesh mask\nDP / conventional TCP LM',size=7.6)
    arrow(ax,(.752,.630),(.752,.612),color=GREEN)
    b(ax,.560,.564,.382,.046,'Saved paths + refined candidate pools',face=old.LIGHT,size=7.6)
    arrow(ax,(.752,.564),(.752,.547),color=GREEN)
    b(ax,.560,.480,.382,.065,'Source + LOD gap > 20 mm\nNonadjacent self separation',face='#E6F0EA',edge=GREEN,size=7.8)
    arrow(ax,(.752,.480),(.752,.451),color=GREEN);ax.text(.77,.462,'fail',fontsize=6.8,color=GREEN)
    b(ax,.560,.376,.382,.071,'Necessary saved-pool reselection\nClearance mask → DP\nConventional TCP LM only if needed',face='#E6F0EA',edge=GREEN,size=7.5)
    arrow(ax,(.752,.376),(.752,.355),color=GREEN)
    b(ax,.560,.286,.382,.066,'Linear-joint interval acceptance\nPoint-motion bounds + adaptive subdivision',size=7.5)
    ax.plot([.942,.969,.969,.942],[.513,.513,.320,.320],color=GREEN,ls='--',lw=.8)
    arrow(ax,(.969,.320),(.942,.320),color=GREEN,ls='--')
    ax.text(.980,.417,'Pass: reuse',rotation=90,ha='center',fontsize=6.8,color=GREEN)
    arrow(ax,(.752,.286),(.752,.264),color=GREEN)
    b(ax,.560,.194,.382,.067,'Independent FCL + inclusion review\nResolve ambiguity; pose / limits / continuity',size=7.4)
    arrow(ax,(.752,.194),(.752,.173),color=GREEN)
    b(ax,.560,.101,.382,.069,'Final geometric acceptance\nOnly accepted paths proceed',face='#E6F0EA',edge=GREEN,size=7.8)
    ax.plot([.560,.503,.503,.423],[.320,.320,.140,.140],color=ORANGE,ls='--',lw=.8)
    ax.plot([.560,.503],[.227,.227],color=ORANGE,ls='--',lw=.8)
    ax.plot([.560,.503],[.135,.135],color=ORANGE,ls='--',lw=.8)
    arrow(ax,(.503,.140),(.423,.140),color=ORANGE,ls='--')
    ax.text(.513,.20,'Fail / unresolved',rotation=90,ha='center',va='center',fontsize=6.6,color=ORANGE)
    arrow(ax,(.752,.101),(.752,.062),color=GREEN)
    b(ax,.526,.008,.460,.051,'Representative accepted paths: Isaac Sim\nSame saved commands; independent TCP measurements',face=old.LIGHT,edge=GREEN,size=7.2)
    fig.subplots_adjust(left=.015,right=.985,bottom=.015,top=.99)
    save(fig,2)

def budget():
    data=rows('results/aggregate/v3/task_metrics.csv')
    flow=[x for x in data if x['cohort']=='fast_all162_cpp_seed1']
    numeric=[x for x in data if x['cohort']=='fast_all162_numeric_seed1']
    assert len(flow)==len(numeric)==162
    fig,axes=plt.subplots(1,2,figsize=(175/25.4,72/25.4),sharey=True)
    for ax,maximum,panel in zip(axes,[5,50],['(a) Short budget','(b) Full budget']):
        old.fp.budgets(ax,flow,BLUE,'Gen. kinematic (V3)','-',maximum)
        old.fp.budgets(ax,numeric,ORANGE,'Numeric IK (V3)','--',maximum)
        ax.set_title(panel,loc='left');ax.axvline(2.5,color=GRAY,ls=':',lw=.7)
    axes[0].set_ylabel('Cumulative success (%)')
    axes[0].plot(2.5,141/162*100,'o',ms=3,color=BLUE)
    axes[0].annotate('141/162 (87.04%)',(2.5,141/162*100),xytext=(-68,9),textcoords='offset points',color=BLUE,fontsize=7.5)
    axes[0].plot(2.5,15/162*100,'o',ms=3,color=ORANGE)
    axes[0].annotate('15/162 (9.26%)',(2.5,15/162*100),xytext=(3.15,4.5),textcoords='data',color=ORANGE,fontsize=7.5,arrowprops=dict(arrowstyle='-',color=ORANGE,lw=.6))
    axes[1].text(48,85,'152/162',color=BLUE,ha='right');axes[1].text(48,99,'159/162',color=ORANGE,ha='right',va='bottom')
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.55,1.01))
    fig.subplots_adjust(left=.09,right=.985,bottom=.2,top=.81,wspace=.14)
    save(fig,3,action='same step data and layout; annotation repositioned')

def trace():
    data=rows('results/aggregate/v4/W004_optimization_trace.csv');records=[]
    fig,axes=plt.subplots(1,3,figsize=(175/25.4,83/25.4))
    for method,label,color,ls in zip(METHODS,['Flange LM','TCP LM','Bounded TCP LM'],[ORANGE,GREEN,BLUE],['--',':','-']):
        r=[x for x in data if x['method']==method];valid=next((j for j,x in enumerate(r) if good(x)),None)
        stopped=r if valid is None else r[:valid+1];shown=[x for x in stopped if float(x['seconds'])<=2.5]
        t=np.array([float(x['seconds']) for x in shown]);assert np.all(np.diff(t)>=0)
        ys=[np.array([float(x[k]) for x in shown]) for k in ['position_max_mm','rotation_max_deg']]
        ys.append(np.array([max(float(x['mjac_revolute_deg'])/7,float(x['mjac_prismatic_mm'])/20) for x in shown]))
        for a,y in zip(axes,ys):
            assert np.all(y>0);a.plot(t,y,color=color,ls=ls,lw=.75,marker='.',ms=1.7,label=label,alpha=.9)
            if valid is not None:a.plot(t[-1],y[-1],'o',ms=4,mfc='white',mec=color,zorder=6)
        if valid is not None:
            axes[1].annotate(f'First valid\n{t[-1]:.3f} s',xy=(t[-1],ys[1][-1]),xytext=(.48,.48),textcoords='axes fraction',fontsize=7.3,color=BLUE,arrowprops=dict(arrowstyle='-',color=BLUE,lw=.65))
        records.append(dict(method=method,raw_observations=len(r),short_budget_observations=len(shown),first_valid_s=None if valid is None else float(r[valid]['seconds']),complete_run_last_seconds=float(r[-1]['seconds'])))
    for a,title,label,limit in zip(axes,['(a) TCP position','(b) TCP orientation','(c) Joint continuity'],['Max. error (mm)','Max. error (deg)','Normalized adjacent change'],[.1,.1,1]):
        a.set(xlim=(0,2.5),yscale='log',xlabel='Computation time (s)',ylabel=label,title=title)
        a.axhline(limit,color='#303030',ls='-.',lw=.8)
        a.annotate(f'Limit: {limit:g}',xy=(.98,limit),xycoords=a.get_yaxis_transform(),xytext=(0,4),textcoords='offset points',ha='right',va='bottom',fontsize=7)
        a.grid(axis='y',which='major',alpha=.2,lw=.45);a.tick_params(labelsize=7)
        a.yaxis.set_major_locator(LogLocator(base=10,numticks=5));a.yaxis.set_minor_formatter(NullFormatter())
        a.title.set_fontsize(8.1);a.xaxis.label.set_size(7.6);a.yaxis.label.set_size(7.6)
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.53,1))
    fig.subplots_adjust(left=.08,right=.985,bottom=.19,top=.80,wspace=.44)
    CHECKS['W004_short_budget']=records;save(fig,5)

def clearance():
    # Reuse the original plot function and change only its colliding annotation.
    captured=[];previous=v3.save;previous_out=v3.PUBLIC
    v3.save=lambda fig,*args,**kwargs:captured.append(fig);v3.PUBLIC=OUT/'data';v3.PUBLIC.mkdir(exist_ok=True)
    try:v3.clearance()
    finally:v3.save=previous;v3.PUBLIC=previous_out
    fig=captured[0];ax=fig.axes[1]
    for t in list(ax.texts):
        if t.get_text()=='20 mm':t.remove()
        elif t.get_color()==ORANGE:t.set_y(30)
    handles,labels=ax.get_legend_handles_labels()
    handles.append(Line2D([0],[0],color=GRAY,ls=':',lw=1));labels.append('20 mm nominal gap')
    ax.legend(handles,labels,loc='upper right',frameon=False,fontsize=7.1)
    for t in fig.texts:t.set_text('White ticks in repaired bars: conservative interval lower bounds.');t.set_fontsize(7.2)
    SOURCES.update(v3.SOURCES);save(fig,6,action='annotation correction only')

def configs():
    repair_dir=BASE_PRIVATE/'reused_frames/v42_comparison';repair=frames(repair_dir)
    manifest=read(repair_dir/'render_manifest.json')
    for scene in manifest['scenes']:
        assert scene['mesh_arrays_before']==scene['mesh_arrays_after'] and scene['source_file_unchanged']
    fig,axes=plt.subplots(2,2,figsize=(175/25.4,129/25.4))
    pairs=[([repair[task+'_'+v] for v in ['V41','V42']],repair_dir) for task in ['R12_W002','R22_W024']]
    checks=[]
    for row,(pair,directory) in enumerate(pairs):
        for field in ['camera_eye','camera_center','sample_index']:assert pair[0][field]==pair[1][field]
        with np.load(source(pair[0]['source_npz'])) as a,np.load(source(pair[1]['source_npz'])) as b:
            for field in ['target','T_C_B0','T_C_O','T_F_TCP']:assert np.array_equal(a[field],b[field])
        for col,f in enumerate(pair):
            check_frame(f,directory)
            task=['R12_W002','R22_W024'][row];gap=f['source_surface_distance_mm']
            assert f['sample_index']==0 and f['sample_count']==[12,131][row]
            assert not f['highlighted_links'] and f['environment_colliding_states']==0
            audit=ROOT/'results/v42'/('audit_flow' if col==0 else 'audit_repairs')/('flow_'+task)
            assert sha(source(audit/'summary.json'))==f['fcl_audit_sha256']
            with np.load(source(audit/'queries.npz')) as query,np.load(ROOT/f['source_npz']) as saved:
                matches=np.flatnonzero(np.all(query['q']==saved['q'][f['sample_index']],axis=1));assert len(matches)>0
                distance=float(query['distance_m'][matches[0],:21].min()*1000)
                assert np.isclose(gap,distance,rtol=0,atol=1e-9)
                assert not query['intersection'][matches[0],:21].any()
            title=f'({chr(97+row*2+col)}) {task}: '+('before reselection' if col==0 else 'after reselection')+f'\n'+('V4.1 saved' if col==0 else 'V4.2 repaired')+f' | node 1/{f["sample_count"]}'
            v3.image_panel(axes[row,col],f,directory,title,gap)
            checks.append(dict(key=f['key'],node=f['sample_index']+1,total=f['sample_count'],node_gap_mm=gap,q_sha256=f['q_sha256'],source_npz=f['source_npz'],same_camera_and_reference=True))
    fig.text(.025,.046,'20 mm nominal clearance: saved-pool candidate reselection at the same reference nodes.',fontsize=7.1)
    fig.text(.025,.021,'Same car, target and camera per row. Source-mesh node gaps; all four configurations are surface-separated.',fontsize=6.9,color=GRAY)
    fig.subplots_adjust(left=.015,right=.985,bottom=.095,top=.92,wspace=.04,hspace=.28)
    CHECKS['configuration_pairs']=checks;SOURCES.update(v3.SOURCES);save(fig,7,True)

def table(i,stem,records,headers,display,caption,sources):
    p=OUT/f'Table{i:02d}_{stem}.csv'
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]),lineterminator='\n');w.writeheader();w.writerows(records)
    md='| '+' | '.join(headers)+' |\n| '+' | '.join(['---']*len(headers))+' |\n'
    md+='\n'.join('| '+' | '.join(map(str,r))+' |' for r in display)
    TABLES[str(i)]=dict(name=p.stem,caption=caption,markdown=md,sources=sources)
    (OUT/(p.stem+'.md')).write_text(f'**表{i} {caption}**\n\n'+md+'\n\n数据来源：'+ '；'.join('`'+s+'`' for s in sources)+'。\n',encoding='utf-8')

def tables():
    manifest=read('data/processed/manifest.json');r=[]
    for robot,v in manifest['robots'].items():r.append(dict(robot=robot,program_targets=v['targets'],regular_paths=v['regular_windows'],process_targets=v['regular_targets'],sampled_points=v['samples']))
    r.append(dict(robot='合计',**{k:sum(x[k] for x in r) for k in list(r[0])[1:]}))
    assert list(r[-1].values())[1:]==[1272,162,535,5796]
    table(1,'dataset',r,['机器人','程序目标点','常规工艺路径','工艺目标点','离散采样点'],[list(x.values()) for x in r],'工业路径数据集统计',['data/processed/manifest.json'])
    tasks=rows('results/aggregate/v3/task_metrics.csv');paired=rows('results/aggregate/v4/v3_paired_first_solution.csv')
    assert len(paired)==152;budgets=[1,2.5,5,10,50];r=[]
    for cohort,label,key in [('fast_all162_numeric_seed1','数值连续 IK','numeric_seconds'),('fast_all162_cpp_seed1','生成式规划','cppflow_seconds')]:
        selected=[x for x in tasks if x['cohort']==cohort];assert len(selected)==162
        counts=[sum(good(x) and float(x['first_valid_seconds'])<=b for x in selected) for b in budgets]
        r.append(dict(method=label,attempts=162,**{f'solved_{b:g}s':c for b,c in zip(budgets,counts)},common_successes=152,common_median_ttv_s=float(np.median([float(x[key]) for x in paired]))))
    assert [list(x.values())[2:7] for x in r]==[[0,15,91,124,159],[123,141,141,145,152]]
    table(2,'planning_performance',r,['方法','1 s','2.5 s','5 s','10 s','50 s','共同成功 TTV 中位数/s'],[[x['method']]+[f'{x[f"solved_{b:g}s"]}/162' for b in budgets]+[f'{x["common_median_ttv_s"]:.3f}'] for x in r],'全量运动学规划性能（V3 同批，152 条共同成功任务）',['results/aggregate/v3/task_metrics.csv','results/aggregate/v4/v3_paired_first_solution.csv'])
    CHECKS['paired_efficiency']=dict(common=152,flow_faster=sum(float(x['cppflow_seconds'])<float(x['numeric_seconds']) for x in paired),median_ratio=float(np.median([float(x['numeric_seconds'])/float(x['cppflow_seconds']) for x in paired])))
    quality=rows('results/paper_final_v3/E3_common44_quality.csv');tasks=rows('results/aggregate/v4/kinematic_tasks.csv')
    maps=[{(x['task_id'],x['seed']):x for x in tasks if x['method']==m and good(x)} for m in METHODS];common=set(maps[0])&set(maps[1])&set(maps[2]);assert len(common)==44
    metrics=['position_max_mm','rotation_max_deg','revolute_step_deg','rail_step_mm','first_valid_seconds']
    for m,d,q in zip(METHODS,maps,quality):
        assert q['method']==m
        for k in metrics:assert np.isclose(np.median([float(d[key][k]) for key in common]),float(q[k]),rtol=0,atol=1e-12)
    r=[dict(metric=k,Flange_LM=float(quality[0][k]),TCP_LM=float(quality[1][k]),Bounded_TCP_LM=float(quality[2][k])) for k in metrics]
    labels=['最大 TCP 位置误差/mm','最大 TCP 姿态误差/°','最大相邻转轴变化/°','最大相邻外轴变化/mm','首次有效解时间/s']
    disp=[[label]+[f'{x[k]:.{5 if i<2 else 4}f}' for k in list(x)[1:]] for i,(label,x) in enumerate(zip(labels,r))]
    table(3,'optimization_quality',r,['指标','基础法兰 LM','常规 TCP LM','有界 TCP LM'],disp,'优化路径质量（三方法共同成功的 44 次运行，任务级中位数）',['results/paper_final_v3/E3_common44_quality.csv','results/aggregate/v4/kinematic_tasks.csv'])
    rates=rows('results/paper_final_v3/E4_pass_rates.csv');pair=rows('results/paper_final_v3/E4_paired_runtime.csv');assert len(pair)==31
    r=[]
    for m,v,label,key in [('Flow','mesh_off','生成式规划＋事后检查',None),('Flow','mesh_on','生成式规划＋网格反馈','flow_s'),('NumericPose-DP','mesh_on','数值候选＋网格反馈','numeric_s')]:
        x=next(x for x in rates if x['method']==m and x['variant']==v and x['subset']=='All 33')
        r.append(dict(method=label,passed=int(x['passed']),attempts=33,common_successes=31 if key else '',common_median_ttv_s=float(np.median([float(a[key]) for a in pair])) if key else ''))
    assert [x['passed'] for x in r]==[26,31,31]
    table(4,'original_mesh_performance',r,['原网格方法','通过数/33','共同成功 TTV 中位数/s'],[[x['method'],f'{x["passed"]}/33',f'{x["common_median_ttv_s"]:.3f}' if x['common_median_ttv_s']!='' else '—'] for x in r],'原网格配置性能（seed 1，计时不含新增间距修正及独立审计）',['results/paper_final_v3/E4_pass_rates.csv','results/paper_final_v3/E4_paired_runtime.csv','results/aggregate/v4/collision_tasks.csv'])
    sim=rows('results/aggregate/v42/simulation_results.csv');checks=rows('results/paper_final_v3/E5_simulation_checks.csv')
    assert sum(int(x['dense_states']) for x in sim)==238 and all(x['passed']=='True' and x['commanded_q_bitwise_equal']=='True' for x in sim)
    r=[dict(task=x['key'].replace('flow_',''),dense_states=int(x['dense_states']),position_max_mm=float(x['tcp_position_max_mm']),rotation_max_deg=float(x['tcp_rotation_max_deg']),dense_interval_lower_mm=float(x['dense_source_interval_lower_mm'])) for x in sim]
    disp=[[x['task'],x['dense_states'],f'{x["position_max_mm"]:.6f}',f'{x["rotation_max_deg"]:.8f}',f'{x["dense_interval_lower_mm"]:.3f}'] for x in r]+[['合计',238,'—','—','—']]
    table(5,'v42_simulation',r,['工艺路径','加密命令状态数','最大位置误差/mm','最大姿态误差/°','加密路径源区间下界/mm'],disp,'四条 V4.2 修正路径的 Isaac Sim 仿真验证',['results/aggregate/v42/simulation_results.csv','results/paper_final_v3/E5_simulation_checks.csv'])
    CHECKS['table5_dense_vs_original_interval']=dict(R12_W018_dense_mm=r[1]['dense_interval_lower_mm'],original_path_mm=99.562)
    for x in sim:
        folder=ROOT/'results/v42/validation'/x['key']
        assert sha(source(folder/'dense/reference.npz'))==x['reference_sha256']
        assert sha(source(folder/'isaac/measurements.npz'))==x['measurement_sha256']

def main():
    OUT.mkdir(parents=True,exist_ok=True);PRIVATE.mkdir(parents=True,exist_ok=True)
    baseline=read('results/paper_final_v3/delivery_verification.json')
    for a in baseline['artifacts']:assert sha(source(a['path']))==a['sha256']
    scene();framework();budget();copy(4,'E3_01_optimization_ablation')
    trace();clearance();configs();copy(8,'E5_01_isaac_motion',True);tables()
    SOURCES.update(v3.SOURCES)
    for p in ['src/industrial_cppflow/tcp_optimization.py','src/industrial_cppflow/stable_lm.py','src/industrial_cppflow/clearance_scene.py','scripts/v42_replan.py']:source(p)
    assert len(FIGURES)==8 and len(TABLES)==5
    record=dict(status='BUILT',script_sha256=sha(__file__),figures=FIGURES,tables=TABLES,checks=CHECKS,sources=SOURCES,
        no_new_training=True,no_new_planning=True,no_new_experiments=True,no_new_CAD_renders=True)
    write(PRIVATE/'figure_sources.json',record)
    write(OUT/'table_data.json',TABLES)
    pdfs=[(PRIVATE if FIGURES[str(i)]['private'] else OUT)/(name(i)+'.pdf') for i in range(1,9)]
    combined=PRIVATE/'PAPER_SUBMISSION_8_FIGURES.pdf'
    if combined.exists():combined.unlink()
    subprocess.run(['pdfunite',*map(str,pdfs),str(combined)],check=True)
    review=PRIVATE/'review';review.mkdir(exist_ok=True)
    for i,p in enumerate(pdfs,1):
        subprocess.run(['pdftoppm','-scale-to','1600','-png','-singlefile',str(p),str(review/f'Fig{i:02d}')],check=True,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    print(json.dumps(dict(status='BUILT',figures=8,tables=5,source_files=len(SOURCES)),ensure_ascii=False))

def update_figure7_only():
    """Explicit focused revision; retain all other seven figures byte for byte."""
    history=PRIVATE/'history/fig07_intersection_20261204'
    baseline=json.loads((history/'FREEZE_MANIFEST.json').read_text(encoding='utf-8'))
    record=json.loads((PRIVATE/'figure_sources.json').read_text(encoding='utf-8'))
    assert baseline['status']=='FROZEN'
    keep=[a for a in baseline['artifacts'] if '/Fig07_' not in a['path']]
    for a in keep:assert sha(ROOT/a['path'])==a['sha256']
    FIGURES.update(record['figures']);SOURCES.update(record['sources']);CHECKS.update(record['checks'])
    configs()
    for a in keep:assert sha(ROOT/a['path'])==a['sha256']
    record.update(script_sha256=sha(__file__),figures=FIGURES,sources=SOURCES,checks=CHECKS,
                  revision='Figure 7 clearance-only comparison',other_seven_figure_formats_unchanged=21)
    write(PRIVATE/'figure_sources.json',record)
    pdfs=[(PRIVATE if FIGURES[str(i)]['private'] else OUT)/(name(i)+'.pdf') for i in range(1,9)]
    combined=PRIVATE/'PAPER_SUBMISSION_8_FIGURES_clearance_rev.pdf'
    if combined.exists():combined.unlink()
    subprocess.run(['pdfunite',*map(str,pdfs),str(combined)],check=True)
    subprocess.run(['pdftoppm','-scale-to','1600','-png','-singlefile',str(pdfs[6]),str(PRIVATE/'review/Fig07')],check=True)
    print(json.dumps(dict(status='BUILT',updated_figures=[7],unchanged_figure_formats=21,unchanged_tables=5),ensure_ascii=False))

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--figure7-only',action='store_true')
    args=parser.parse_args()
    update_figure7_only() if args.figure7_only else main()
