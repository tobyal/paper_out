"""Render the two paper figures from the aggregate CSV alone."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/"results/aggregate/sec43_exp1"
ORDER = ("Numerical","Untrained","Ours")
COLORS = ("#B36C39","#468473","#426C96")
INK = "#253745"
plt.rcParams.update({"font.family":"DejaVu Sans","font.size":8,"text.color":INK,"axes.labelcolor":INK,
                     "axes.spines.top":False,"axes.spines.right":False,"axes.linewidth":.65,
                     "axes.edgecolor":INK,"axes.labelsize":8,"xtick.labelsize":7.4,"ytick.labelsize":7.4,
                     "xtick.color":INK,"ytick.color":INK,"legend.fontsize":7.3,"pdf.fonttype":42,
                     "svg.fonttype":"none","svg.hashsalt":"sec43-exp1","mathtext.fontset":"dejavusans"})


def render(rows, key, label, name, decimals, preview=False):
    ks = [1,10,175]
    fig, ax = plt.subplots(figsize=(88/25.4,64/25.4), dpi=300)
    fig.subplots_adjust(left=.201,right=.984,bottom=.209,top=.819)
    centers = np.arange(len(ks))
    ax.set_axisbelow(True)
    ax.yaxis.grid(True,color="#E3E9ED",linewidth=.55)
    ax.set(xlim=(-.50,2.50),ylim=(0,111),xticks=centers,xticklabels=ks,
           yticks=np.arange(0,101,20),xlabel="Candidates per target, $K$",ylabel=label)
    ax.yaxis.set_major_formatter(PercentFormatter(100, decimals=0))
    ax.tick_params(axis="x",length=0,pad=4)
    ax.tick_params(axis="y",length=2.3,pad=2.6)
    annotations = []
    for j,(method,color) in enumerate(zip(ORDER,COLORS)):
        heights = [float(rows[k,method][key]) for k in ks]
        bars = ax.bar(centers+.306*(j-1),heights,width=.263,label=method,color=color,zorder=3)
        for bar,val in zip(bars,heights):
            x = bar.get_x()+bar.get_width()/2
            annotations.append(ax.annotate(f"{val:.{decimals}f}", (x,val), xytext=(0,2.5),
                               textcoords="offset points",ha="center",va="bottom",fontsize=6.2,color=INK))
    fig.legend(loc="upper center",bbox_to_anchor=(.52,.995),frameon=False,ncol=3,
               handlelength=1.05,handleheight=.77,handletextpad=.40,columnspacing=1.12)
    fig.canvas.draw()
    boxes = [a.get_window_extent(fig.canvas.get_renderer()) for a in annotations]
    assert not any(a.overlaps(b) for i,a in enumerate(boxes) for b in boxes[i+1:])
    for ext in ("png","pdf","svg"):
        meta={"svg":{"Date":None},"pdf":{"CreationDate":None}}.get(ext,{})
        file = DATA/f"{name}.{ext}"
        fig.savefig(file,dpi=600 if ext=="png" else 300,metadata=meta,facecolor="white")
        if ext=="svg":
            lines=file.read_text(encoding="utf-8").splitlines()
            file.write_text("\n".join(x.rstrip() for x in lines)+"\n",encoding="utf-8")
    if preview:
        folder = ROOT/"results/sec43_exp1"
        folder.mkdir(parents=True,exist_ok=True)
        fig.savefig(folder/f"{name}_review.png",dpi=210)
    plt.close(fig)


def main(preview=False):
    with (DATA/"training_effectiveness.csv").open(encoding="utf-8",newline="") as f:
        rows = {(int(r["K"]),r["method"]):r for r in csv.DictReader(f)}
    assert len(rows)==9
    for (k,m),r in rows.items():
        assert int(r["targets"])==1000 and int(r["candidates"])==1000*k
        assert abs(int(r["solved_targets"])/10-float(r["target_success_pct"]))<1e-6
        assert abs(int(r["valid_candidates"])/(10*k)-float(r["candidate_valid_pct"]))<1e-6
    render(rows,"target_success_pct","Target success rate","Fig04a_target_success",1,preview)
    render(rows,"candidate_valid_pct","Valid candidate rate","Fig04b_candidate_validity",2,preview)


if __name__=="__main__":
    import sys
    main("--preview" in sys.argv)
