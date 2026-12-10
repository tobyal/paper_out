"""Paper figures drawn solely from audited aggregate tables."""

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.ticker import MultipleLocator

PUBLIC = Path(__file__).resolve().parents[1] / "results/aggregate/v53"
NAVY, TEAL, BRICK = "#244364", "#087E75", "#AD4A2C"


def rows(name):
    with (PUBLIC / f"{name}.csv").open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def style(axes):
    for ax in axes:
        ax.grid(axis="y", color="#DBE1E8", linewidth=0.7)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color("#ACB9C6")
        ax.tick_params(length=0, pad=6)


def save(fig, name):
    for suffix in ("png", "pdf"):
        fig.savefig(
            PUBLIC / f"{name}.{suffix}",
            dpi=220,
            bbox_inches="tight",
            facecolor="white",
            metadata={"Creator": "V5.3 reproducible figures"},
        )
    plt.close(fig)


def mechanism():
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.75), layout="constrained")
    style(axes)
    a, b = axes
    witness = {row["model"]: row for row in rows("fixed_rail_ablation") if row["subset"] == "witness"}
    keys = ["shared", "translation", "rotation", "relative"]
    data = [int(witness[k]["jointly_clear"]) for k in keys]
    bars = a.bar(np.arange(4), data, width=0.62, color=[NAVY, NAVY, TEAL, TEAL])
    a.bar_label(bars, padding=4, fontweight="bold")
    a.set_xticks(np.arange(4), ["Shared", "Translation\nonly", "Rotation\nonly", "Both"])
    a.set_ylabel("Feasible witness nodes (of 20)")
    a.yaxis.set_major_locator(MultipleLocator(5))
    a.set_ylim(0, 20.7)
    a.set_title("A   Fixed-rail tool ablation", loc="left", fontweight="bold", pad=12)
    screen = rows("standoff_screen")
    x = [int(r["offset_mm"]) for r in screen]
    y = [int(r["hit_windows"]) for r in screen]
    b.plot(x, y, color=BRICK, lw=2, marker="o", ms=5)
    for i, j in zip(x, y):
        shift = 9 if i in (10, 20, 30) else 0
        b.annotate(str(j), (i, j), xytext=(shift, 6), textcoords="offset points", ha="center", color=BRICK)
    b.set(
        xticks=x,
        xlabel="Common axial offset (mm)",
        ylabel="Windows with intersection (of 162)",
        ylim=(0, 106),
    )
    b.set_title("B   Whole tool at reference nodes", loc="left", fontweight="bold", pad=12)
    save(fig, "geometry_sensitivity")


def comparison():
    fig, axes = plt.subplots(1, 2, figsize=(10.4, 3.85), layout="constrained", width_ratios=[1, 1.32])
    style(axes)
    a, b = axes
    configs = rows("configurations")
    assert len(configs) == 5
    labels = ["Shared", "Frame\ntrial", "CAD", "CAD +\n30¹", "CAD +\n80²"]
    values = [int(r["passed"]) for r in configs]
    bars = a.bar(np.arange(5), values, color=[NAVY] * 4 + [TEAL], width=0.64)
    a.bar_label(bars, padding=3, fontsize=10)
    a.set(
        xticks=np.arange(5),
        xticklabels=labels,
        ylim=(0, 185),
        yticks=[0, 40, 80, 120, 162],
        ylabel="Passing windows (of 162)",
    )
    a.set_title("A   Arm geometry and Isaac TCP", loc="left", fontweight="bold", pad=12)
    r = [x for x in rows("gun_intervals") if x["group"] == "prior"]
    columns = ["over_20_mm", "under_margin", "intersection", "uncertified", "no_valid_commands"]
    active = [k for k in columns if any(int(z[k]) for z in r)]
    for position, k in enumerate(active):
        index = columns.index(k)
        v = [
            sum(int(z[k]) for z in r if z["campaign"] == name)
            for name in ["V52_replay", "uniform_standoff"]
        ]
        pos = np.arange(2) + (position - (len(active) - 1) / 2) * 0.165
        bars = b.bar(
            pos,
            v,
            width=0.15,
            color=[TEAL, "#C8923E", BRICK, "#76528C", "#97A6B3"][index],
            label=[">20 mm", "0–20 mm", "Intersection", "Unresolved", "No path"][index],
        )
        b.bar_label(bars, padding=3, fontsize=9)
    b.set(xticks=[0, 1], xticklabels=["Shared", "CAD + 80²"], ylim=(0, 165), ylabel="Windows (of 162)")
    b.set_title("B   Whole-tool interval check", loc="left", fontweight="bold", pad=12)
    b.legend(loc="upper left", ncol=2, fontsize=8.5, frameon=False, columnspacing=1)
    fig.supxlabel(
        "¹ 30 mm along the ECCO_75 axis only.    ² 80 mm along each active nozzle axis.",
        fontsize=9,
        color="#455366",
    )
    save(fig, "validation_scope")


if __name__ == "__main__":
    plt.rcParams.update({"font.size": 10, "axes.titlesize": 11, "pdf.fonttype": 42})
    mechanism()
    comparison()
