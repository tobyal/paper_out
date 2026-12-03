"""Reproduce the December 2026 paper figures from frozen V3/V4.1 evidence.

Run from industrial_cppflow with the planning environment. No planning/training
is performed. Private paths are read only; only scalar statistics go to the
public directory. Use --compose after paper_render_saved_paths.py completes.
"""
import argparse
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import LogLocator, NullFormatter, MaxNLocator

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from industrial_cppflow.geometry import tool_poses, angular_distance

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'results/paper_figures'
PRIVATE = ROOT / 'results/paper_figures_private'
AGG = ROOT / 'results/aggregate'
BLUE, ORANGE, GREEN, GRAY = '#426C96', '#B67A49', '#668C7D', '#70757A'
COLORS = [ORANGE, GREEN, BLUE]
METHODS = ['Flange LM', 'TCP LM', 'TCP + bounded SO3 LM']
LABELS = ['Flange LM', 'TCP LM', 'TCP + bounded SO(3) LM']
SOURCES = {}
CHECKS = {}
STATS = {}
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 8.5,
    'axes.labelsize': 8.5, 'axes.titlesize': 9, 'legend.fontsize': 7.5,
    'xtick.labelsize': 8, 'ytick.labelsize': 8, 'axes.spines.top': False,
    'axes.spines.right': False, 'pdf.fonttype': 42, 'ps.fonttype': 42,
    'svg.fonttype': 'none', 'savefig.facecolor': 'white', 'figure.facecolor': 'white',
    'axes.linewidth': .65, 'lines.linewidth': 1.15})


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def source(path):
    path = Path(path)
    SOURCES[path.relative_to(ROOT).as_posix()] = sha(path)
    return path


def read(name):
    with source(AGG / name).open(newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def good(row):
    return str(row['success']).lower() == 'true'


def number(row, key):
    return float(row[key])


def table(name, rows, private=False):
    base = PRIVATE if private else OUT
    base.mkdir(parents=True, exist_ok=True)
    with (base / (name + '.csv')).open('w', newline='', encoding='utf-8-sig') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
        w.writeheader(); w.writerows(rows)


def save(fig, name, private=False):
    base = PRIVATE if private else OUT
    base.mkdir(parents=True, exist_ok=True)
    # Fixed physical canvas size, no bbox='tight' expansion or post-hoc scaling.
    for ext in ('pdf', 'svg', 'png'):
        fig.savefig(base / (name + '.' + ext), dpi=600)
    plt.close(fig)


def grid(ax):
    ax.grid(axis='y', color='#DDE1E4', linewidth=.45, zorder=0)
    ax.set_axisbelow(True)


def budget_count(rows, budget):
    return sum(good(r) and float(r['first_valid_seconds']) <= budget for r in rows)


def budgets(ax, rows, color, label, ls, maximum):
    times = sorted(float(r['first_valid_seconds']) for r in rows if good(r))
    times = np.array([v for v in times if v <= maximum])
    ax.step(np.r_[0, times, maximum], np.r_[0, 100*np.arange(1, len(times)+1)/len(rows), 100*len(times)/len(rows)],
            where='post', color=color, label=label, linestyle=ls)
    ax.set(xlim=(0, maximum), ylim=(0, 100), yticks=np.arange(0, 101, 20), xlabel='Computation budget (s)')
    grid(ax)


def scalar_figures():
    v3 = read('v3/task_metrics.csv'); v4 = read('v4/kinematic_tasks.csv')
    flow = [r for r in v3 if r['cohort'] == 'fast_all162_cpp_seed1']
    num = [r for r in v3 if r['cohort'] == 'fast_all162_numeric_seed1']
    confirm = [r for r in v4 if r['cohort'] == 'confirmation_all162']
    assert len(flow) == len(num) == len(confirm) == 162
    assert [budget_count(x, 50) for x in (flow,num,confirm)] == [152,159,153]
    assert [budget_count(x, 2.5) for x in (flow,num)] == [141,15]
    assert {r['task_id'] for r in flow} == {r['task_id'] for r in num}
    CHECKS['E2_denominators_and_budget_counts'] = 'PASS: 162 each, failures retained'
    table('E2_budget_counts', [dict(cohort=name, attempts=162, budget_s=t,
        solved=budget_count(rows,t), success_percent=100*budget_count(rows,t)/162)
        for name,rows in [('V3 Flow',flow),('V3 Numeric',num),('V4.1 independent confirmation',confirm)] for t in [1,2.5,5,50]])
    fig, axes = plt.subplots(1,2,figsize=(175/25.4,72/25.4),sharey=True)
    for ax, maximum, panel in zip(axes,[5,50],['(a) Short budget','(b) Full budget']):
        budgets(ax,flow,BLUE,'Generative (V3)','-',maximum)
        budgets(ax,num,ORANGE,'Numerical IK (V3)','--',maximum)
        ax.set_title(panel,loc='left');ax.axvline(2.5,color=GRAY,ls=':',lw=.7)
    axes[0].set_ylabel('Cumulative success (%)')
    for y,label,offset,color in [(141/162*100,'141/162 (87.04%)',(-68,9),BLUE),(15/162*100,'15/162 (9.26%)',(-100,16),ORANGE)]:
        axes[0].plot(2.5,y,'o',ms=3,color=color)
        axes[0].annotate(label,(2.5,y),xytext=offset,textcoords='offset points',color=color,fontsize=7.5)
    axes[1].text(48,85,'152/162',color=BLUE,ha='right')
    axes[1].text(48,99,'159/162',color=ORANGE,ha='right',va='bottom')
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.55,1.01))
    fig.subplots_adjust(left=.09,right=.985,bottom=.2,top=.81,wspace=.14)
    save(fig,'E2_01_budget_success')

    pairs = read('v4/v3_paired_first_solution.csv')
    f = {r['task_id']:r for r in flow if good(r)};n = {r['task_id']:r for r in num if good(r)}
    ids = sorted(f.keys() & n.keys())
    assert len(ids)==152 and set(ids)=={r['task_id'] for r in pairs}
    for p in pairs:
        assert float(p['cppflow_seconds'])==float(f[p['task_id']]['first_valid_seconds'])
        assert float(p['numeric_seconds'])==float(n[p['task_id']]['first_valid_seconds'])
    fx=np.array([float(f[i]['first_valid_seconds']) for i in ids]);nx=np.array([float(n[i]['first_valid_seconds']) for i in ids])
    faster=int(sum(fx<nx));ratio=float(np.median(nx/fx));assert faster==144
    STATS['E2_paired']={'n':152,'flow_faster':faster,'median_numeric_over_flow':ratio}
    fig,ax=plt.subplots(figsize=(85/25.4,105/25.4))
    markers=['o','s','^','D']
    for station,marker in zip(['R11','R12','R21','R22'],markers):
        ix=[j for j,i in enumerate(ids) if i.startswith(station)]
        ax.scatter(nx[ix],fx[ix],s=16,marker=marker,facecolors='none',edgecolors=BLUE,linewidths=.65,label=station)
    lo=min(fx.min(),nx.min())*.72;hi=max(fx.max(),nx.max())*1.4
    ax.plot([lo,hi],[lo,hi],color=GRAY,ls='--',lw=.8)
    ax.set(xscale='log',yscale='log',xlim=(lo,hi),ylim=(lo,hi),xlabel='Numerical IK first solution (s)',ylabel='Generative first solution (s)')
    ax.set_aspect('equal',adjustable='box');ax.grid(which='major',alpha=.2,lw=.5)
    fig.text(.21,.975,'Joint successes: 152\nGenerative faster: 144/152\nMedian paired ratio: %.2f'%ratio,va='top',fontsize=8)
    fig.legend(*ax.get_legend_handles_labels(),loc='lower center',ncol=4,frameon=False,fontsize=7,handletextpad=.25,columnspacing=.65,bbox_to_anchor=(.57,.005))
    fig.subplots_adjust(left=.21,right=.97,bottom=.18,top=.80);save(fig,'E2_02_paired_runtime')
    keys=['position_max_mm','rotation_max_deg','revolute_step_deg','rail_step_mm','motion_revolute_rad','motion_prismatic_m']
    table('E2_paired_quality', [dict(method=label,common_successes=len(ids),**{
        ('motion_prismatic_mm' if k=='motion_prismatic_m' else k):float(np.median([float(d[i][k]) for i in ids]))*(1000 if k=='motion_prismatic_m' else 1)
        for k in keys}) for label,d in [('Generative V3',f),('Numerical IK V3',n)]])

    fresh=read('v3/fresh_models.csv')
    selected=[r for r in fresh if r['model']=='v2_20k' and r['method'] in ['IKFlow_pose_LM','uniform_pose_LM']]
    assert len(selected)==6 and all(int(r['targets'])==1000 for r in selected)
    assert sorted(int(r['target_success_count']) for r in selected)==[453,705,959,997,1000,1000]
    table('E1_fresh_IK', [dict(model=r['model'],method=r['method'],K=r['K'],targets=r['targets'],LM_steps=15,success=r['target_success_count'],success_percent=100*float(r['target_success_rate']),weights_sha256=r['weights_sha256']) for r in selected])

    oc=read('v4/optimization_comparison.csv');pooled={r['method']:r for r in oc if r['seed']=='pooled_runs'}
    expected=[[34,37,40,46],[29,36,40,44],[39,46,46,48]]
    budget=['1','2.5','5','50'];fig,ax=plt.subplots(figsize=(175/25.4,75/25.4));x=np.arange(4)
    for j,(m,label,color,hatch) in enumerate(zip(METHODS,LABELS,COLORS,['//','..',''])):
        rows=[r for r in v4 if r['method']==m]
        vals=[budget_count(rows,float(t)) for t in budget]
        assert vals==expected[j] and vals==[int(pooled[m]['solved_by_'+t+'s']) for t in budget]
        assert len(rows)==48
        bars=ax.bar(x+(j-1)*.25,np.array(vals)/48*100,.23,color=color,edgecolor='white',linewidth=.5,hatch=hatch,label=label,zorder=3)
        for bar,k in zip(bars,vals):ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()-2,f'{k}/48',ha='center',va='top',color='white',fontsize=7.2,bbox=dict(facecolor=color,edgecolor='none',pad=.5))
    ax.set(xticks=x,xticklabels=budget,xlabel='Computation budget (s)',ylabel='Success (%)',ylim=(0,100),yticks=range(0,101,20));grid(ax)
    fig.legend(*ax.get_legend_handles_labels(),loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.54,1.01))
    fig.subplots_adjust(left=.09,right=.985,bottom=.19,top=.85);save(fig,'E3_01_optimization_ablation')
    maps=[{(r['task_id'],r['seed']):r for r in v4 if r['method']==m and good(r)} for m in METHODS]
    common=sorted(set(maps[0])&set(maps[1])&set(maps[2]));assert len(common)==44
    assert all(len({d[k]['target_sha256'] for d in maps})==1 for k in common)
    quality=[dict(method=m,common_successes=44,**{k:float(np.median([float(d[i][k]) for i in common])) for k in ['position_max_mm','rotation_max_deg','revolute_step_deg','rail_step_mm','first_valid_seconds']}) for m,d in zip(METHODS,maps)]
    table('E3_common44_quality',quality);STATS['E3_common44_quality']=quality
    table('E3_common44_sample_ids',[dict(task_id=i,seed=s) for i,s in common])
    CHECKS['E3_pooled_counts_and_common_target_hashes']='PASS'

    trace=read('v4/W004_optimization_trace.csv');fig,axes=plt.subplots(3,2,figsize=(175/25.4,150/25.4),sharex='col')
    trace_info=[]
    for j,(m,label,color,ls) in enumerate(zip(METHODS,LABELS,COLORS,['--',':','-'])):
        rows=[r for r in trace if r['method']==m];first=next((i for i,r in enumerate(rows) if good(r)),None)
        shown=rows if first is None else rows[:first+1]
        t=np.array([float(r['seconds']) for r in shown]);assert np.all(np.diff(t)>=0)
        yy=[np.array([float(r[k]) for r in shown]) for k in ['position_max_mm','rotation_max_deg']]
        yy.append(np.array([max(float(r['mjac_revolute_deg'])/7,float(r['mjac_prismatic_mm'])/20) for r in shown]))
        trace_info.append(dict(method=m,raw_observations=len(rows),shown_observations=len(shown),first_success_s=None if first is None else float(rows[first]['seconds']),final_observation_s=float(rows[-1]['seconds'])))
        for row,y in enumerate(yy):
            assert np.all(y>0)
            for col in range(2):axes[row,col].plot(t,y,color=color,ls=ls,lw=.7,marker='.',ms=1.7,label=label,alpha=.88)
            if first is not None:
                for col in range(2):axes[row,col].plot(t[-1],y[-1],'o',ms=4,mfc='white',mec=color,zorder=6)
    for i,yl in enumerate(['Max. TCP position\nerror (mm)','Max. TCP rotation\nerror (deg)','Normalized\nadjacent change']):
        axes[i,0].set_ylabel(yl)
        for j in range(2):
            ax=axes[i,j];ax.set_yscale('log');ax.set_xlim(0,2.5 if j==0 else 50.05)
            ax.axhline(.1 if i<2 else 1,color='#222222',ls='-.',lw=.8)
            ax.grid(which='major',axis='y',alpha=.2,lw=.45)
            ax.yaxis.set_major_locator(LogLocator(base=10,numticks=5));ax.yaxis.set_minor_formatter(NullFormatter())
            ax.text(.97,.95,'Limit: '+('0.1' if i<2 else '1'),transform=ax.transAxes,ha='right',va='top',fontsize=7,bbox=dict(facecolor='white',alpha=.85,edgecolor='none',pad=1))
    for i in range(3):
        lo=min(axes[i,0].get_ylim()[0],axes[i,1].get_ylim()[0]);hi=max(axes[i,0].get_ylim()[1],axes[i,1].get_ylim()[1])
        for j in range(2):axes[i,j].set_ylim(lo,hi)
    axes[0,0].set_title('(a) Short budget',loc='left');axes[0,1].set_title('(b) Full recorded run',loc='left')
    axes[2,0].set_xlabel('Elapsed computation (s)');axes[2,1].set_xlabel('Elapsed computation (s)')
    success_row=next(r for r in trace if r['method']==METHODS[2] and good(r))
    axes[1,0].annotate('First valid: 1.276 s',xy=(float(success_row['seconds']),float(success_row['rotation_max_deg'])),xytext=(.5, .45),textcoords='axes fraction',color=BLUE,fontsize=7.6,arrowprops=dict(arrowstyle='-',color=BLUE,lw=.6))
    fig.legend(*axes[0,0].get_legend_handles_labels(),loc='upper center',ncol=3,frameon=False,bbox_to_anchor=(.55,1))
    fig.subplots_adjust(left=.13,right=.985,bottom=.09,top=.90,hspace=.15,wspace=.27);save(fig,'E3_02_W004_optimization_trace')
    STATS['E3_trace']=trace_info;table('E3_trace_audit',trace_info)

    collision=read('v4/collision_tasks.csv');read('v4/collision_comparison.csv')
    selections=[('Flow','mesh_off'),('Flow','mesh_on'),('NumericPose-DP','mesh_on')]
    cr=[[r for r in collision if r['method']==m and r['variant']==v and r['seed']=='1'] for m,v in selections]
    assert [len(r) for r in cr]==[33,33,33]
    assert [sum(good(r) for r in rows) for rows in cr]==[26,31,31]
    assert len({r['task_id'] for rows in cr for r in rows})==33
    table('E4_pass_rates',[dict(method=m,variant=v,subset=sub,attempts=len(s),passed=sum(good(r) for r in s)) for (m,v),rows in zip(selections,cr) for sub,s in [('All 33',rows),('R12 all 24',[r for r in rows if r['task_id'].startswith('R12')]),('Other representative 9',[r for r in rows if not r['task_id'].startswith('R12')])]])
    a={r['task_id']:r for r in cr[1] if good(r)};b={r['task_id']:r for r in cr[2] if good(r)};ci=sorted(a.keys()&b.keys());assert len(ci)==31
    aa=np.array([float(a[i]['first_valid_seconds']) for i in ci]);bb=np.array([float(b[i]['first_valid_seconds']) for i in ci]);assert sum(aa<bb)==30
    STATS['E4_paired']={'n':31,'flow_faster':int(sum(aa<bb)),'flow_median_s':float(np.median(aa)),'numeric_median_s':float(np.median(bb))}
    table('E4_paired_runtime',[dict(task_id=i,flow_s=float(a[i]['first_valid_seconds']),numeric_s=float(b[i]['first_valid_seconds']),flow_k=a[i]['k'],flow_refine=a[i]['refine_steps'],numeric_k=b[i]['k'],numeric_refine=b[i]['refine_steps']) for i in ci])
    fig,axes=plt.subplots(1,2,figsize=(175/25.4,83/25.4),gridspec_kw={'width_ratios':[1.12,1]})
    ax=axes[0];heights=np.array([26,31,31])/33*100
    bars=ax.bar(range(3),heights,color=[GRAY,BLUE,ORANGE],hatch=['//','','..'],width=.64,zorder=3,edgecolor='white')
    for bar,count,color in zip(bars,[26,31,31],[GRAY,BLUE,ORANGE]):ax.text(bar.get_x()+bar.get_width()/2,bar.get_height()-3,f'{count}/33',ha='center',va='top',color='white',bbox=dict(facecolor=color,edgecolor='none',pad=.5))
    ax.set(xticks=range(3),xticklabels=['Flow\npost-check','Flow\nmesh feedback','Numerical\nmesh planning'],ylim=(0,100),yticks=range(0,101,20),ylabel='Complete-path pass rate (%)');grid(ax);ax.set_title('(a) All 33 tasks, seed 1',loc='left')
    ax=axes[1];lo=min(aa.min(),bb.min())*.8;hi=max(aa.max(),bb.max())*1.25
    for station,marker in zip(['R11','R12','R21','R22'],markers):
        ix=[j for j,i in enumerate(ci) if i.startswith(station)];ax.scatter(bb[ix],aa[ix],s=19,marker=marker,facecolors='none',edgecolors=BLUE,linewidths=.8,label=station)
    ax.plot([lo,hi],[lo,hi],'--',color=GRAY,lw=.8);ax.set(xscale='log',yscale='log',xlim=(lo,hi),ylim=(lo,hi),xlabel='Numerical mesh-on time (s)',ylabel='Flow mesh-on time (s)');ax.set_aspect('equal',adjustable='box')
    ax.text(.03,.97,'Flow faster: 30/31',va='top',transform=ax.transAxes,fontsize=7.5)
    ax.legend(loc='lower right',ncol=2,fontsize=6.8,handletextpad=.25,columnspacing=.5)
    ax.set_title('(b) 31 joint successes',loc='left');ax.grid(alpha=.2,lw=.45)
    fig.subplots_adjust(left=.085,right=.985,bottom=.23,top=.88,wspace=.38);save(fig,'E4_01_mesh_performance')
    CHECKS['E4_seed1_denominator_and_paired_counts']='PASS: 33/31; mesh-off times excluded'
    simulation_errors()


def simulation_errors():
    sims=read('v4/simulation_results.csv');curves=[];summary=[];total=0
    for s in sims:
        task=s['task_id'];version='v3' if s['generation'].startswith('V3') else 'v4'
        base=ROOT/'results'/version/'validation'/task
        rp=source(base/'dense/reference.npz');mp=source(base/'isaac/measurements.npz')
        assert sha(rp)==s['dense_reference_sha256'] and sha(mp)==s['simulator_measurements_sha256']
        src=ROOT/'results'/version/('r12_mesh_paired' if version=='v3' else 'cross_station_flow')/task/'mesh_on/path.npz'
        dense=json.loads(source(base/'dense/dense_validation.json').read_text())
        assert sha(source(src))==dense['source_sha256']==s['source_path_sha256']
        with np.load(rp) as d:ref={k:d[k] for k in d.files}
        with np.load(mp) as d:measured={k:d[k] for k in d.files}
        assert np.array_equal(ref['q'],measured['q']) and np.array_equal(ref['poses'],measured['reference'])
        fcl=json.loads(source(base/'fcl/validation.json').read_text());matched=[r for r in fcl['results'] if r['reference_sha256']==sha(rp)]
        assert len(matched)==1 and matched[0]['self_colliding_states']==matched[0]['environment_colliding_states']==0
        actual=tool_poses(measured['actual'],ref['T_F_TCP']);target=ref['nominal_tcp_target']
        pos=np.linalg.norm(actual[:,:3]-target[:,:3],axis=1)*1000;rot=np.rad2deg(angular_distance(actual[:,3:],target[:,3:]))
        assert len(pos)==int(s['dense_samples'])==matched[0]['sample_count']
        assert np.isclose(pos.max(),float(s['isaac_tcp_position_max_mm']),atol=1e-6)
        assert np.isclose(rot.max(),float(s['isaac_tcp_rotation_max_deg']),atol=1e-6)
        total+=len(pos);label=task+' ('+('V3, s0' if version=='v3' else 'V4.1, s1')+')'
        curves.append((label,pos,rot))
        summary.append(dict(task_id=task,generation=s['generation'],seed=s['seed'],dense_samples=len(pos),position_max_mm=float(pos.max()),rotation_max_deg=float(rot.max()),position_zero_values=int(sum(pos==0)),rotation_zero_values=int(sum(rot==0)),collision_states=0))
        table('E5_'+task+'_scalar_errors',[dict(dense_index=i,normalized_index=i/(len(pos)-1),position_error_mm=float(p),rotation_error_deg=float(r)) for i,(p,r) in enumerate(zip(pos,rot))])
    assert total==891;table('E5_simulation_checks',summary);STATS['E5']=summary
    fig,axes=plt.subplots(1,2,figsize=(175/25.4,84/25.4))
    for (label,pos,rot),color,ls in zip(curves,[ORANGE,GREEN,BLUE,'#8A6799'],['--',':','-','-.']):
        x=np.linspace(0,1,len(pos))
        for ax,y in zip(axes,[pos,rot]):ax.plot(x,np.maximum(y,1e-8),color=color,ls=ls,lw=1,label=label)
    for ax in axes:
        ax.set_yscale('log');ax.axhline(.1,color='black',ls='--',lw=.8);ax.text(.98,.1,'0.1 limit',ha='right',va='bottom',fontsize=7)
        ax.set(xlim=(0,1),xlabel='Normalized dense sample index');ax.set_ylim(top=.18)
        ax.grid(axis='y',which='major',alpha=.2,lw=.5)
    axes[0].set(ylabel='TCP position error (mm)',title='(a) Position');axes[1].set(ylabel='TCP rotation error (deg)',title='(b) Orientation')
    fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.53,1.01))
    fig.subplots_adjust(left=.105,right=.985,bottom=.18,top=.76,wspace=.29);save(fig,'E5_02_isaac_errors')
    CHECKS['E5_same_inputs_hashes_recomputed_TCP_and_FCL']='PASS: 4 cases, 891 states'


def compose(render_dir):
    from PIL import Image
    render_dir=Path(render_dir);manifest=json.loads((render_dir/'render_manifest.json').read_text())
    assert manifest['status']=='PASSED' and len(manifest['frames'])==10
    lookup={r['key']:r for r in manifest['frames']}
    def panel(ax,key,title):
        r=lookup[key];file=render_dir/r['image'];assert sha(file)==r['image_sha256']
        ax.imshow(Image.open(file));ax.axis('off');ax.set_title(title,loc='left',pad=4,fontsize=8.2)
    fig,axes=plt.subplots(2,2,figsize=(175/25.4,126/25.4))
    for row,(task,n,generation) in enumerate([('R12_W005',174,'V3'),('R22_W024',131,'V4.1')]):
        for col,variant in enumerate(['mesh_off','mesh_on']):
            key=task+'_'+variant;r=lookup[key]
            panel(axes[row,col],key,f'({chr(97+row*2+col)}) {task}, {generation}, node {r["sample_index"]+1}/{n}\n'+('Post-check: '+str(n)+'/'+str(n)+' intersecting states' if col==0 else 'Mesh feedback: 0/'+str(n)+' intersecting states'))
    fig.text(.015,.015,'Red: FCL-intersecting link 4. Cyan: reference TCP. Gray line: nominal TCP offset.',fontsize=7.5)
    fig.subplots_adjust(left=.005,right=.995,bottom=.06,top=.94,wspace=.015,hspace=.20)
    save(fig,'E4_02_mesh_configuration_cases',private=True)
    fig,axes=plt.subplots(2,3,figsize=(175/25.4,94/25.4))
    for row,task in enumerate(['R11_W002','R22_W024']):
        for col,phase in enumerate(['start','middle','end']):
            key=task+'_'+phase;r=lookup[key]
            panel(axes[row,col],key,f'({chr(97+row*3+col)}) {task}\nDense node {r["sample_index"]+1}/{r["sample_count"]}')
    fig.text(.015,.015,'Cyan: reference TCP. Gray line: nominal offset. Dense nodes are not production time.',fontsize=7.5)
    fig.subplots_adjust(left=.005,right=.995,bottom=.07,top=.91,wspace=.015,hspace=.22)
    save(fig,'E5_01_isaac_motion',private=True)
    table('render_node_index',[{k:r[k] for k in ['key','source_npz','source_npz_sha256','sample_index','sample_count','q_sha256','usd_fk_position_difference_mm','usd_fk_rotation_difference_deg','image','image_sha256']} for r in manifest['frames']],private=True)
    # A separate true-coordinate view makes the short, partly occluded TCP
    # curves legible without exaggerating motion or changing the CAD renders.
    fig=plt.figure(figsize=(175/25.4,91/25.4))
    for j,task in enumerate(['R11_W002','R22_W024']):
        base=ROOT/'results/v4/validation'/task
        with np.load(base/'dense/reference.npz') as ref,np.load(base/'isaac/measurements.npz') as measured:
            target=ref['nominal_tcp_target'].copy();actual=tool_poses(measured['actual'],ref['T_F_TCP'])
            assert np.array_equal(ref['q'],measured['q'])
        origin=target[0,:3];t=(target[:,:3]-origin)*1000;a=(actual[:,:3]-origin)*1000
        ax=fig.add_subplot(1,2,j+1,projection='3d')
        ax.plot(*t.T,color=GRAY,lw=1.8,label='Reference TCP')
        ax.plot(*a.T,color=BLUE,lw=1,ls='--',label='Isaac TCP')
        for i,marker,label in [(0,'o','Start'),(len(t)//2,'^','Middle'),(len(t)-1,'s','End')]:
            ax.scatter(*t[i],s=17,marker=marker,color=BLUE,edgecolor='white',linewidth=.4,label=label)
        ax.set_title(f'({chr(97+j)}) {task}',loc='left',pad=5)
        ax.set(xlabel='Delta x (mm)',ylabel='Delta y (mm)',zlabel='Delta z (mm)')
        span=np.ptp(t,axis=0);lim=max(float(max(span)),1.)*.58;center=(t.max(axis=0)+t.min(axis=0))/2
        ax.set_xlim(center[0]-lim,center[0]+lim);ax.set_ylim(center[1]-lim,center[1]+lim);ax.set_zlim(center[2]-lim,center[2]+lim)
        ax.set_box_aspect((1,1,1));ax.view_init(elev=24,azim=-58)
        for axis in [ax.xaxis,ax.yaxis,ax.zaxis]:axis.set_major_locator(MaxNLocator(nbins=4,prune='both'))
        ax.tick_params(labelsize=7,pad=0);ax.xaxis.labelpad=2;ax.yaxis.labelpad=2;ax.zaxis.labelpad=2
    fig.legend(*ax.get_legend_handles_labels(),loc='upper center',ncol=5,frameon=False,bbox_to_anchor=(.5,1.005),columnspacing=1,fontsize=7.5)
    fig.text(.04,.035,'Nominal B0 axes; origin shifted to each reference start. Equal spatial scales within each panel.',fontsize=7.2)
    fig.subplots_adjust(left=.025,right=.965,bottom=.14,top=.86,wspace=.12)
    save(fig,'E5_03_tcp_paths_optional',private=True)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--compose',type=Path);args=p.parse_args()
    if args.compose:compose(args.compose);return
    OUT.mkdir(parents=True,exist_ok=True);scalar_figures()
    commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    report=dict(status='PASSED',source_commit=commit,scope='Industrial Nominal Simulation',checks=CHECKS,statistics=STATS,
        sources=SOURCES,script_sha256=sha(__file__),rendering='Scalar figures: true vector PDF/SVG; 600 dpi PNG; private image compositions are separate.',
        limitations='Discrete modeled main-chain / three-car-mesh intersections only; commanded q; kinematic playback, not dynamic tracking.')
    (OUT/'figure_verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({'status':'PASSED','checks':CHECKS,'statistics':STATS},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
