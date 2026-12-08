"""Draw the compact framework and interval figures for the nine-figure manuscript."""
import argparse
import json
from pathlib import Path

import numpy as np
from matplotlib.patches import FancyBboxPatch, Rectangle

from paper_ori2_figures import (
    BLUE, CHECKS, GRAY, GREEN, ORANGE, PRIVATE, RED, SCENE,
    arrow, data, dimensions, fig5, frame_image, frozen, graph, plt, projection, sha,
)


def panel_box(ax, x, y, width, height, fill, edge):
    ax.add_patch(FancyBboxPatch((x,y),width,height,boxstyle='round,pad=.008',
                                fc=fill,ec=edge,lw=.72,zorder=0))


def framework():
    fig = plt.figure(figsize=dimensions(122))
    ax = fig.add_axes([.025,.027,.95,.95])
    ax.set(xlim=(0,1),ylim=(0,1))
    ax.axis('off')

    ax.text(.025,.955,'OFFLINE',color=GRAY,weight='bold')
    for x, title, subtitle in [
        (.263,'Sample 1P + 6R','Joint limits'),
        (.535,'Forward kinematics','Synthetic q and flange pose'),
        (.810,'Train conditional IKFlow','Frozen inverse model'),
    ]:
        ax.text(x,.939,title,ha='center',weight='bold')
        ax.text(x,.895,subtitle,ha='center',fontsize=7.4,color=GRAY)
    arrow(ax,(.353,.939),(.426,.939))
    arrow(ax,(.646,.939),(.694,.939))
    ax.axhline(.858,color='#CBD5DB',lw=.65)

    ax.text(.025,.818,'ONLINE',color=GRAY,weight='bold')
    ax.text(.520,.811,'C1  Generative candidate planning',ha='center',weight='bold',color=BLUE)
    thumb = fig.add_axes([.055,.600,.208,.169])
    frame = frozen.frames(SCENE)['oblique']
    frame_image(thumb,SCENE,frame)
    curves, _ = frozen.load_assigned_references()
    path = next(row['xyz'] for row in curves if row['task_id']=='R11_W002')
    thumb.plot(*projection(path,frame).T,color=ORANGE,lw=1.2)
    thumb.set(xlim=(340,1860),ylim=(1085,15))
    ax.text(.144,.577,'TCP reference → flange poses',ha='center',fontsize=7.4)
    arrow(ax,(.268,.684),(.341,.684))
    ax.text(.513,.727,r'$z_k$ shared over all targets',ha='center',weight='bold',fontsize=8)
    ax.text(.513,.679,'IKFlow candidate sequences',ha='center',fontsize=7.7)
    ax.text(.513,.632,r'$\hat{q}_{i,k}=G_\phi(z_k;y_i)$',ha='center',fontsize=8.1,color=BLUE)
    arrow(ax,(.804,.875),(.647,.758),BLUE)
    arrow(ax,(.662,.682),(.715,.682),BLUE)
    graph(ax,.732,.631,.206,.118,chosen=[2,2,1,1,0])
    ax.text(.835,.582,'Generative candidate space',ha='center',weight='bold',fontsize=7.7)
    ax.text(.835,.551,'Layered graph for DP search',ha='center',color=GRAY,fontsize=7.25)

    ax.plot([.835,.835,.255,.255],[.536,.520,.520,.492],color=BLUE,lw=.85)
    arrow(ax,(.255,.521),(.255,.493),BLUE)
    arrow(ax,(.744,.520),(.744,.493),GREEN)
    panel_box(ax,.030,.124,.451,.364,'#F2F7FA',BLUE)
    panel_box(ax,.519,.124,.451,.364,'#F1F7F3',GREEN)
    ax.text(.255,.459,'FAST KINEMATIC MODE',ha='center',weight='bold',color=BLUE)
    ax.text(.744,.459,'MESH-CONSTRAINED MODE',ha='center',weight='bold',color=GREEN)

    ax.text(.255,.414,'C2  Bounded-scale TCP optimization',ha='center',weight='bold',color=BLUE,fontsize=8)
    ax.text(.255,.377,'DP initialization',ha='center',fontsize=7.5)
    arrow(ax,(.255,.365),(.255,.344),BLUE)
    ax.text(.255,.315,'TCP pose correction',ha='center',weight='bold',fontsize=7.6)
    ax.text(.255,.281,'TCP residual · Joint scaling · Bounded backtracking',
            ha='center',fontsize=7.0,color=BLUE)
    arrow(ax,(.051,.316),(.051,.231),BLUE)
    arrow(ax,(.460,.231),(.460,.316),BLUE)
    ax.text(.255,.223,'Path-difference update',ha='center',weight='bold',fontsize=7.6)
    ax.text(.255,.159,'TCP pose, limits and continuity acceptance',ha='center',fontsize=7.4)

    ax.text(.744,.418,'TCP refinement → Mesh screening + DP',ha='center',fontsize=7.6)
    arrow(ax,(.744,.404),(.744,.379),GREEN)
    ax.text(.744,.358,'Saved paths + refined candidate pool',ha='center',fontsize=7.6)
    arrow(ax,(.744,.345),(.744,.322),GREEN)
    ax.text(.744,.282,'C3  Clearance-aware reselection\nand interval verification',
            ha='center',weight='bold',color=GREEN,fontsize=8.0,linespacing=1.1)
    ax.text(.744,.221,'Clearance screening → Configuration reselection',ha='center',fontsize=7.3)
    arrow(ax,(.744,.206),(.744,.186),GREEN)
    ax.text(.744,.158,'Interval bounds and independent audit',ha='center',fontsize=7.4)
    arrow(ax,(.744,.116),(.744,.087),GREEN)
    ax.text(.744,.052,'Isaac Sim replay of accepted paths',ha='center',weight='bold',fontsize=8.0)
    ax.text(.255,.052,'Accepted kinematic path',ha='center',weight='bold',fontsize=8.0)
    return fig


def interval_decisions(ax):
    ax.set(xlim=(0,1),ylim=(0,1))
    ax.axis('off')
    for y,label,result,color in [
        (.76,'Motion bound clears','Accept',GREEN),
        (.46,'Midpoint violates clearance','Reject',RED),
        (.16,'Inconclusive bound','Bisect recursively',BLUE),
    ]:
        left,middle,right = .035,.115,.195
        ax.plot([left,right],[y,y],color=color,lw=1.65)
        ax.plot([left,right],[y,y],ls='None',marker='o',ms=3.5,mfc='white',mec=color)
        if color==GREEN:
            ax.plot(middle,y,marker='o',ms=3.1,color=color)
        elif color==RED:
            ax.plot(middle,y,marker='x',ms=5.5,mew=1.3,color=color)
        else:
            ax.plot([middle,middle],[y-.07,y+.07],color=color,lw=1.25)
        ax.text(.22,y,label,va='center',fontsize=7.0)
        arrow(ax,(.635,y),(.703,y),color,mutation_scale=8)
        ax.text(.72,y,result,va='center',fontsize=7.15,weight='bold',color=color)


def compact_intervals():
    # Use the plotted matrices and exact saved DP traces from the earlier audit.
    fig = fig5()
    fig.set_size_inches(*dimensions(104))
    matrix_axes = fig.axes[:2]
    for axis in fig.axes[2:]:
        axis.remove()
    for axis, label, x, row in zip(
        matrix_axes,['Original mesh · 659/768','20 mm source + LOD · 602/768'],
        [.090,.553],[18,55],
    ):
        axis.set_position([x,.527,.420,.304])
        axis.set_title(f'{label} · DP Row {row}',loc='left',fontsize=7.75,pad=5)
        axis.set_xlabel('Reference node',fontsize=7.5,labelpad=2)
    fig.legends[0].set_bbox_to_anchor((.52,.941))
    fig.text(.025,.963,'(a) R12_W002 · saved 64 × 12 candidate masks',fontsize=8.5,weight='medium')
    fig.text(.025,.396,'(b) Interval validation and thin-obstacle control',fontsize=8.5,weight='medium')
    decisions = fig.add_axes([.028,.044,.508,.295])
    interval_decisions(decisions)

    control = data('results/v42/controls/crossing/queries.npz')
    ordered = np.argsort(control['q'][:,0])
    distances = control['distance_m'][ordered,0]*1000
    assert np.allclose(distances,[900,0,900])
    assert control['intersection'][ordered,0].tolist()==[False,True,False]
    block = fig.add_axes([.560,.046,.414,.289])
    block.set(xlim=(-1.29,1.29),ylim=(-.53,.53),aspect='equal')
    block.axis('off')
    block.add_patch(Rectangle((-.05,-.5),.1,1,facecolor='#D4DEE3',edgecolor=GRAY,lw=.64))
    block.plot([-1.1,1.1],[0,0],':',color=GRAY,lw=.78)
    for x,distance,label in zip(control['q'][ordered,0],distances,['Start','Midpoint','End']):
        color = RED if distance==0 else GREEN
        block.add_patch(Rectangle((x-.05,-.05),.1,.1,fc=color,ec='white',lw=.55,zorder=4))
        block.text(x,.27,label,ha='center',fontsize=7.2,weight='bold',color=color,
                   bbox=dict(fc='white',ec='none',alpha=.95,pad=.6))
        block.text(x,-.27,f'{distance:.0f} mm',ha='center',fontsize=7.4,color=color,
                   bbox=dict(fc='white',ec='none',alpha=.95,pad=.6))
    fig.text(.765,.025,'Saved surface distances · top view',ha='center',fontsize=7.1,color=GRAY)
    CHECKS['control_gaps_mm'] = distances.tolist()
    return fig


def main(output):
    output.mkdir(parents=True,exist_ok=True)
    for path in ['scripts/paper_ori2_compact_methods.py','scripts/paper_ori2_figures.py',
                 'scripts/v42_controls.py','src/industrial_cppflow/clearance_scene.py']:
        frozen.source(path)
    files = {}
    for builder,stem in [(framework,'Fig02_planning_framework'),
                         (compact_intervals,'Fig03_geometry_reselection_intervals')]:
        fig = builder()
        for extension in ['pdf','svg','png']:
            path = output/f'{stem}.{extension}'
            fig.savefig(path,dpi=600)
            files[path.name] = sha(path)
        plt.close(fig)
    report = dict(files=files,sources=frozen.SOURCES,checks=CHECKS,
                  heights_mm={'Fig02':122,'Fig03':104})
    (output/'compact_methods_manifest.json').write_text(
        json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=PRIVATE/'compact_methods')
    main(parser.parse_args().output)
