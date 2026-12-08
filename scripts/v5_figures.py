"""New V5 scalar paper figures and per-task TCP error curves; frozen figures untouched."""
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from v5_common import *
PUBLIC=ROOT/'results/aggregate/v5'
def rows(name):
    with (PUBLIC/(name+'.csv')).open(encoding='utf-8') as f:return list(csv.DictReader(f))
def save(fig,name):
    for ext in ['png','pdf','svg']:
        path=PUBLIC/(name+'.'+ext);fig.savefig(path,dpi=600,bbox_inches='tight')
        if ext=='svg':path.write_text('\n'.join(x.rstrip() for x in path.read_text().splitlines())+'\n')
    plt.close(fig)
plt.rcParams.update({'font.size':9,'pdf.fonttype':42,'svg.fonttype':'none','axes.spines.top':False,'axes.spines.right':False})
summary=read(PUBLIC/'summary.json');assert summary['status']!='RUNNING_NOT_FINAL','Finalize evidence before making publication figures'
r=rows('robot_results');x=np.arange(4);fig,ax=plt.subplots(figsize=(6.9,3.4))
for j,(key,label,color) in enumerate([('initial_success','Initial mesh-on','#426C96'),('primary_geometry_passed','Primary 20 mm geometry','#B67A49'),('final_simulation_passed','Final validated','#46856C')]):
    values=[int(z[key]) for z in r];bars=ax.bar(x+(j-1)*.24,values,.24,label=label,color=color)
    ax.bar_label(bars,fontsize=8,padding=2)
ax.set(xticks=x,xticklabels=[z['robot']+' (n='+z['population']+')' for z in r],ylabel='Accepted independent windows',ylim=(0,65));ax.legend(ncol=3,fontsize=8,loc='upper center');ax.grid(axis='y',alpha=.2);fig.tight_layout();save(fig,'V5_coverage')
r=rows('clearance_sensitivity');fig,ax=plt.subplots(figsize=(5.7,3.3));values=[int(z['accepted']) for z in r]
ax.plot([int(z['nominal_environment_margin_mm']) for z in r],values,'o-',color='#426C96')
for z,n in zip(r,values):ax.annotate(str(n),(int(z['nominal_environment_margin_mm']),n),xytext=(0,7),textcoords='offset points',ha='center')
ax.set(xlabel='Nominal environment separation (mm)',ylabel='Accepted initial paths / 162',xticks=[0,5,10,20],ylim=(0,170));ax.grid(alpha=.2);fig.tight_layout();save(fig,'V5_clearance_sensitivity')
paths=rows('task_results');passed=[r for r in paths if r['final_status']=='PASSED'];fig,axes=plt.subplots(1,2,figsize=(6.9,3.2));colors={'R11':'#426C96','R12':'#B67A49','R21':'#46856C','R22':'#8C6D9E'}
for robot,color in colors.items():
    group=[r for r in passed if r['robot']==robot]
    for ax,field in zip(axes,['final_position_max_mm','final_rotation_max_deg']):ax.scatter([int(r['final_states']) for r in group],[float(r[field]) for r in group],s=17,color=color,label=robot,alpha=.8)
for ax,label in zip(axes,['Maximum TCP position error (mm)','Maximum TCP orientation error (deg)']):
    ax.axhline(.1,color='#AA3333',ls='--',lw=1,label='Acceptance limit');ax.set(xlabel='Dense commanded states per window',ylabel=label,yscale='log');ax.grid(alpha=.2)
axes[0].legend(fontsize=7,ncol=2);fig.tight_layout();save(fig,'V5_tcp_validation')
curve_dir=OUT/'error_curves';curve_dir.mkdir(exist_ok=True);verification=[]
for row in passed:
    task=row['task'];version=row['final_version'];base=OUT if version=='primary' else OUT/'supplements'/version
    source=base/'validation'/task/'isaac/measurements.npz';data=load(source);q=data['q']
    fig,axes=plt.subplots(2,1,figsize=(7,4.8),sharex=True)
    for ax,key,label in zip(axes,['tcp_position_error_mm','tcp_rotation_error_deg'],['TCP position error (mm)','TCP orientation error (deg)']):
        values=data[key];ax.plot(np.arange(len(values)),values,lw=.8,color=colors[task[:3]]);ax.axhline(.1,color='#AA3333',ls='--',lw=.8)
        if np.all(values>0):ax.set_yscale('log')
        ax.set_ylabel(label);ax.grid(alpha=.2)
    axes[0].set_title(task+' | '+version);axes[-1].set_xlabel('Commanded state index (not production time)');fig.tight_layout();fig.savefig(curve_dir/(task+'.png'),dpi=200);plt.close(fig)
    verification.append(dict(task=task,version=version,states=len(q),measurement_sha256=sha(source),curve_sha256=sha(curve_dir/(task+'.png'))))
write(OUT/'figures_verification.json',dict(status='GENERATED_PENDING_VISUAL_REVIEW',public_figures=['V5_coverage','V5_clearance_sensitivity','V5_tcp_validation'],per_task_error_curves=verification))
