"""Render the fixed-distance screening and final verification scopes from public aggregates."""

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parents[1] / "results/aggregate/v54"


def load_table(name):
    with (OUT / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))


def main():
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.1), layout="constrained")
    for a in axes:
        a.grid(axis="y", color="#DDE5E9", linewidth=0.7)
        a.set_axisbelow(True)
    s = [r for r in load_table("fixed_distance_sweep") if r["tool"] == "all"]
    a, b = axes
    d = np.array([int(r["distance_mm"]) for r in s])
    a.plot(d, [int(r["over_20_mm"]) for r in s], marker="o", color="#176A71", label=">20 mm at every node")
    a.plot(
        d, [int(r["intersections"]) for r in s], marker="s", color="#A74632", label="Intersecting windows"
    )
    a.axvspan(80, 182, color="#EBEFF3", alpha=0.7, zorder=0)
    a.axvline(80, color="#586474", ls=":", linewidth=0.7)
    a.set(
        xlabel="Common nozzle-axis offset (mm)",
        ylabel="Process windows (of 162)",
        ylim=(0, 166),
        xticks=[40, 60, 80, 100, 120, 140, 160, 180],
    )
    a.set_title("A   Fixed-distance reference-node screen", loc="left", fontweight="bold")
    a.legend(frameon=False, loc="center right")
    rows = [r for r in load_table("campaigns") if r["campaign"] != "nominal_strict"]
    labels = ["V5.3\nrechecked", "80 mm\nwith spin", "180 mm\nstrict", "180 mm\nwith pose freedom"]
    x = np.arange(len(rows))
    stacks = [
        [int(r["full"]) for r in rows],
        [int(r["main_replay"]) - int(r["full"]) for r in rows],
        [162 - int(r["main_replay"]) for r in rows],
    ]
    bottom = np.zeros(len(rows))
    for values, c, legend in zip(
        stacks,
        ("#176A71", "#D5A650", "#9E5143"),
        ("Full verification", "Main chain and TCP only", "No main chain and TCP pass"),
    ):
        if not any(values):
            continue
        b.bar(x, values, bottom=bottom, color=c, width=0.63, label=legend)
        bottom += values
    for i, count in enumerate(stacks[0]):
        b.text(i, count - 8, str(count), ha="center", va="top", color="white", fontweight="bold")
    b.set(xticks=x, xticklabels=labels, ylim=(0, 185), yticks=[0, 40, 80, 120, 162])
    b.set_title("B   Full-window verification by policy", loc="left", fontweight="bold")
    b.legend(frameon=False, loc="upper center", fontsize=8, ncol=2)
    for suffix in ("svg", "png"):
        fig.savefig(OUT / f"v54_acceptance.{suffix}", dpi=220, facecolor="white", bbox_inches="tight")
    plt.close(fig)
    vector = OUT / "v54_acceptance.svg"
    lines = vector.read_text(encoding="utf-8").splitlines()
    vector.write_text("\n".join(line.rstrip() for line in lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
