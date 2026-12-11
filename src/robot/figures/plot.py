"""Rebuild figures from the submitted CSV files; run from src/robot.

Extra plotting dependency: python -m pip install matplotlib
Then: python figures/plot.py
"""
from pathlib import Path
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10})


def read(name):
    with (ROOT / "results" / f"{name}.csv").open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def success(rows):
    return sum(r["success"] == "1" for r in rows)


def heatmap(ax, rows, title):
    widths = sorted({float(r["width"]) for r in rows})
    lookaheads = sorted({float(r["lookahead"]) for r in rows})
    values = np.array([[success([r for r in rows if float(r["width"]) == w
                                and float(r["lookahead"]) == ld])
                        for ld in lookaheads] for w in widths])
    shown = ax.imshow(values, origin="lower", vmin=0, vmax=5, cmap="YlGnBu", aspect="auto")
    ax.set(xticks=range(len(lookaheads)), xticklabels=lookaheads,
           yticks=range(len(widths)), yticklabels=widths,
           xlabel="Look-ahead l_d (m)", ylabel="Corridor width W (m)", title=title)
    for i in range(len(widths)):
        for j in range(len(lookaheads)):
            ax.text(j, i, f"{values[i,j]}/5", ha="center", va="center",
                    color="white" if values[i,j] >= 4 else "black")
    return shown


def main():
    phase = [r for r in read("phase") if r["split"] == "tuning"]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), layout="constrained")
    for ax, source, title in zip(axes, ("centerline", "astar"), ("Corridor centerline", "A* reference path")):
        shown = heatmap(ax, [r for r in phase if r["path_source"] == source], title)
    fig.colorbar(shown, ax=axes, label="Successful runs out of 5", ticks=range(6), shrink=0.85)
    fig.suptitle("Experiment B | tuning seeds | v_ref = 0.6 m/s")
    fig.savefig(HERE / "phase_comparison.png", dpi=150)
    plt.close(fig)

    matrix = [r for r in read("matrix") if r["split"] == "tuning"]
    planners = ("astar", "astar_smooth", "rrtstar", "rrtstar_smooth")
    labels = ("A*", "A* + shortcut", "RRT*", "RRT* + shortcut")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7), layout="constrained")
    x = np.arange(len(planners))
    for k, ld in enumerate((0.3, 0.6, 1.0)):
        groups = [[r for r in matrix if r["planner"] == p and float(r["lookahead"]) == ld] for p in planners]
        axes[0].bar(x + (k-1)*0.24, [success(rs) for rs in groups], width=0.24, label=f"l_d = {ld} m")
        axes[1].plot(x, [min(float(r["min_clearance"]) for r in rs) for rs in groups],
                     marker="o", label=f"l_d = {ld} m")
    for ax in axes:
        ax.set_xticks(x, labels, rotation=15)
        ax.legend(fontsize=8)
        ax.grid(axis="y", alpha=0.2)
    axes[0].set(ylabel="Successful runs out of 5", ylim=(0, 5.8), yticks=range(6))
    axes[1].set(ylabel="Minimum body clearance across 5 runs (m)")
    axes[1].axhline(0, color="firebrick", linestyle="--", linewidth=1, label="Contact boundary")
    fig.suptitle("Experiment A | tuning seeds | v_ref = 0.6 m/s")
    fig.savefig(HERE / "matrix_comparison.png", dpi=150)
    plt.close(fig)

    noise = read("noise")
    levels = sorted({float(r["noise_std"]) for r in noise})
    fig, ax = plt.subplots(figsize=(8, 4.3), layout="constrained")
    ax.plot(levels, [success([r for r in noise if float(r["noise_std"]) == sd]) / 5 for sd in levels],
            marker="o", label="LiDAR mapping + A* replanning")
    for p, label in zip(planners, labels):
        baseline = success([r for r in matrix if r["planner"] == p and float(r["lookahead"]) == 0.6]) / 5
        ax.plot(levels, [baseline]*len(levels), linestyle="--", label=f"Known map: {label}")
    ax.set(xlabel="LiDAR range noise standard deviation (m)", ylabel="Success rate on 5 tuning seeds",
           ylim=(0, 1.08), xticks=levels, title="Own map vs known map | l_d = 0.6 m | v_ref = 0.6 m/s")
    ax.legend(fontsize=8, loc="lower right")
    ax.grid(alpha=0.2)
    fig.savefig(HERE / "noise_comparison.png", dpi=150)
    plt.close(fig)
    for path in sorted(HERE.glob("*.png")):
        print(f"{path.name}: {path.stat().st_size / 1024:.1f} KB")


if __name__ == "__main__":
    main()
