"""Rebuild the merged Fig. 4 solely from the public, statistical CSVs."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import PercentFormatter
from matplotlib.patches import Rectangle
import numpy as np

BASE = Path(__file__).resolve().parents[1]
DATA = BASE/"results/aggregate/sec43_ikflow"
STEM = "Fig04_generative_candidates"
# The V6 paper palette, 175 mm two-column width and embedded TrueType PDF.
INK, BLUE, GREEN, ORANGE, GRAY = "#253745", "#426C96", "#468473", "#B36C39", "#707A82"
STYLES = {"Uniform": (GRAY, "", "s", "Uniform initial guess"),
          "Untrained": (GREEN, "-.", "^", "Untrained flow"),
          "Ours": (BLUE, "-", "o", "Trained flow"),
          "Numeric": (ORANGE, "--", "D", "Numerical continuous IK")}
plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":8, "axes.titlesize":8.5,
                     "text.color":INK, "axes.labelcolor":INK, "axes.titlecolor":INK,
                     "axes.spines.top":False, "axes.spines.right":False, "axes.linewidth":.65,
                     "axes.edgecolor":INK, "axes.labelsize":8, "xtick.labelsize":7.4,
                     "ytick.labelsize":7.4, "legend.fontsize":7.4, "pdf.fonttype":42,
                     "ps.fonttype":42, "svg.fonttype":"none", "svg.hashsalt":"sec43"})


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def title(ax, text):
    ax.set_title(text, loc="left", fontweight="medium", pad=7)


def fk_panel(ax, rows):
    title(ax, "(a) IK after 15 LM steps")
    ax.set(xlim=(0,1), ylim=(-.2,12.35))
    ax.axis("off")
    for x, name in [(.056, "K"), (.393, "Solved\ntargets"), (.811, "Valid\ncandidates")]:
        ax.text(x,11.61,name,fontsize=7.0,linespacing=1.05,ha="center",va="center",fontweight="medium")
    for j,k in enumerate((1,10,175)):
        y = 9.04-3.52*j
        ax.axhline(y+1.76, color="#CCD6DE", lw=.6)
        ax.text(.057,y,str(k),fontsize=7.15,ha="center",va="center")
        for d,m in enumerate(("Uniform","Untrained","Ours")):
            row, = [r for r in rows if r["method"]==m and int(r["K"])==k]
            c, _, sym, _ = STYLES[m]
            yy = y+1.04*(1-d)
            ax.plot(.159,yy,marker=sym,ms=3.7,markeredgewidth=0,color=c)
            for x, field in [(.218,"success_rate"), (.626,"valid_rate")]:
                v = float(row[field])
                for width, fill, alpha in [(1,"#F0F3F6",1), (v,c,.30)]:
                    ax.add_patch(Rectangle((x,yy-.424),.363*width,.848,facecolor=fill,lw=0,alpha=alpha))
                ax.text(x+.339,yy,f"{v:.1%}",fontsize=7.25,ha="right",va="center")
    ax.axhline(y-1.76, color="#CCD6DE", lw=.6)
    ax.text(.5,-.108,"1,000 independent FK targets",transform=ax.transAxes,fontsize=7.2,ha="center")


def paths_panel(ax, data):
    title(ax, "(b) Path success")
    ax.grid(axis="y",color="#E3E9ED",lw=.55)
    ax.set(xlim=(0,50), ylim=(0,1.04), xlabel="First-valid time (s)", xticks=range(0,51,10),
           yticks=np.linspace(0,1,5))
    ax.yaxis.set_major_formatter(PercentFormatter(1, decimals=0))
    inset = ax.inset_axes([.517,.080,.464,.286])
    inset.set(xlim=(0,10), ylim=(0,1.04), xticks=[0,5,10], xticklabels=["0","5","10 s"], yticks=[0,.5,1])
    inset.yaxis.set_major_formatter(PercentFormatter(1, decimals=0))
    inset.tick_params(axis="both", labelsize=6, pad=1.2, length=2)
    inset.grid(axis="y",color="#E3E9ED",lw=.5)
    for edge in inset.spines.values():
        edge.set_visible(True)
        edge.set_color("#BAC7D1")
        edge.set_linewidth(.55)
    for name in ("Numeric","Untrained","Ours"):
        c, line, _, _ = STYLES[name]
        r = [x for x in data if x["method"]==name]
        x, y = (np.array([float(a[key]) for a in r]) for key in ("time_s","rate"))
        assert x[0]==0 and x[-1]==50 and np.all(np.diff(x)>0) and np.all(np.diff(y)>=0)
        assert y[np.searchsorted(x,20,side="right")-1]>.389, "Inset would cover data"
        for frame in (ax,inset):
            frame.step(x,y,where="post",lw=1.35 if frame==ax else 1.,color=c,ls=line)


def pairs_panel(ax, data):
    title(ax, "(c) Paired times")
    ax.set(xscale="log",yscale="log", xlabel="Comparator (s)",ylabel="Trained flow (s)")
    lim = [.86*min(float(r[k]) for r in data for k in ("reference_s","trained_s")), 60]
    ax.set(xlim=lim,ylim=lim)
    ax.set_xticks([v for v in (.1,1,10,50) if lim[0]<=v], labels=[str(v) for v in (.1,1,10,50) if lim[0]<=v])
    ax.set_yticks([v for v in (.1,1,10,50) if lim[0]<=v], labels=[str(v) for v in (.1,1,10,50) if lim[0]<=v])
    ax.grid(axis="both",color="#E3E9ED",lw=.55)
    ax.set_axisbelow(True)
    ax.plot(lim,lim,ls="--",color=GRAY,lw=.85)
    ax.text(.04,.946,"Trained faster",ha="left",va="top",transform=ax.transAxes,fontsize=6.9)
    for j, name in enumerate(("Numeric","Untrained")):
        c, line, sym, _ = STYLES[name]
        rows = [r for r in data if r["reference"]==name]
        x, y = (np.array([float(a[key]) for a in rows]) for key in ("reference_s","trained_s"))
        assert (x>0).all() and (y>0).all()
        ax.scatter(x,y,marker=sym,s=10 if not j else 13,c=c,alpha=.66,lw=0)
        ax.plot(.063,.842-.082*j,marker=sym,color=c,transform=ax.transAxes,ms=3.6,markeredgewidth=0)
        ax.text(.118,.842-.082*j,f"{(y<x).sum()}/{len(x)}",transform=ax.transAxes,
                fontsize=6.65,color=c,va="center")


def draw(root, dest, pilot=False):
    fk = read_csv(DATA/"fig04a_fk.csv")
    events = read_csv(root/"fig04b_events.csv")
    points = read_csv(root/"fig04c_pairs.csv")
    assert {int(x["total"]) for x in events} == ({24} if pilot else {162})
    fig = plt.figure(figsize=(175/25.4,86/25.4))
    a,b,c = [fig.add_axes([x,.175,w,.606]) for x,w in ((.016,.278),(.371,.292),(.758,.226))]
    fk_panel(a, fk)
    paths_panel(b, events)
    pairs_panel(c, points)
    handles = [Line2D([],[],color=c,ls=ls,marker=m,ms=4.1,mew=0,lw=1.4,label=s)
               for c,ls,m,s in STYLES.values()]
    fig.legend(handles=handles,ncol=4,loc="upper center",bbox_to_anchor=(.5,.987),
               frameon=False,columnspacing=1.48,handletextpad=.52,handlelength=1.8)
    dest.mkdir(exist_ok=True,parents=True)
    if pilot:
        fig.text(.5,.016,"R12 pilot only",ha="center",fontsize=7)
    for suffix in (["png"] if pilot else ["png", "svg", "pdf"]):
        meta = {"pdf":{"CreationDate":None},
                "svg":{"Date":None}}.get(suffix,{})
        fig.savefig(dest/f"{STEM}.{suffix}",dpi=600 if suffix=="png" else 300,facecolor="white",metadata=meta)
        if suffix == "svg":
            # Matplotlib leaves trailing spaces at wrapped SVG path coordinates.
            target = dest/f"{STEM}.svg"
            lines = target.read_text(encoding="utf-8").splitlines()
            target.write_text("\n".join(s.rstrip() for s in lines)+"\n",encoding="utf-8")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--pilot", action="store_true")
    args = parser.parse_args()
    root = BASE/"results/sec43_ikflow/pilot_audit" if args.pilot else DATA
    draw(root, root, args.pilot)
