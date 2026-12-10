"""Plot continuous-node search coverage from the verified scalar aggregates."""

import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

P = Path(__file__).resolve().parents[1] / "results/aggregate/v55"
COLORS = ("#3E4A60", "#BA673C", "#655B93", "#147B72")
LABELS = ("180 mm / 10°", "40–180 mm / 10°", "40–180 mm / 15°", "40–180 mm / 20°")


def main():
    with (P / "continuous_node_search.csv").open() as f:
        rows = list(csv.DictReader(f))
    fig, axes = plt.subplots(1, 2, figsize=(10.3, 3.65), layout="constrained")
    for ax, task in zip(axes, ("R12_W008", "R22_W019")):
        ax.set_title(task, loc="left", fontweight="bold")
        ax.grid(axis="y", alpha=0.23)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.axhline(20, color="#454B53", lw=0.8, ls="--")
        ax.set(xlabel="Reference node (zero-based)", ylim=(0, 48), xticks=[0, 3, 6, 9, 12, 15])
        for mode, c, label, style in zip(
            ("fixed180", "variable", "tilt15", "tilt20"), COLORS, LABELS, ("-", "--", "-", "-")
        ):
            group = sorted(
                (r for r in rows if r["task"] == task and r["mode"] == mode), key=lambda r: int(r["node"])
            )
            assert len(group) == 16
            ax.plot(
                [int(r["node"]) for r in group],
                [float(r["best_mm"]) for r in group],
                color=c,
                marker="o",
                ms=3.2,
                ls=style,
                lw=1.6,
                label=label,
            )
    axes[0].set_ylabel("Best sampled tool clearance (mm)")
    handles, labels = axes[1].get_legend_handles_labels()
    fig.legend(handles, labels, frameon=False, fontsize=8, ncol=4, loc="outside lower center")
    fig.savefig(P / "continuous_clearance.png", dpi=220, bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    main()
