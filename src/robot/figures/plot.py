"""Generate summary figures for the Day 25 Robot branch from results/*.csv."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RES_DIR = ROOT / "results"
OUT_DIR = Path(__file__).resolve().parent


def read_csv(name: str) -> list[dict]:
    with open(RES_DIR / f"{name}.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_phase_heatmap(rows: list[dict]) -> None:
    sources = [("centerline", "Centerline reference (tuning)"), ("astar", "A* path reference (tuning)")]
    available = [s for s in sources if any(r["split"] == "tuning" and r["path_source"] == s[0] for r in rows)]
    fig, axes = plt.subplots(1, len(available), figsize=(6.2 * len(available), 4.6), dpi=130, squeeze=False)
    axes = axes[0]

    for ax, (src, title) in zip(axes, available):
        sub = [r for r in rows if r["split"] == "tuning" and r["path_source"] == src]
        widths = sorted({float(r["width"]) for r in sub})
        lds = sorted({float(r["lookahead"]) for r in sub})
        mat = np.zeros((len(widths), len(lds)), dtype=float)
        for i, w in enumerate(widths):
            for j, ld in enumerate(lds):
                cell = [int(r["success"]) for r in sub if float(r["width"]) == w and float(r["lookahead"]) == ld]
                mat[i, j] = sum(cell)
        im = ax.imshow(mat, cmap="YlGn", vmin=0, vmax=5, aspect="auto", origin="lower")
        ax.set_xticks(range(len(lds)), [f"{ld:.1f}" for ld in lds])
        ax.set_yticks(range(len(widths)), [f"{w:.1f}" for w in widths])
        ax.set_xlabel("Look-ahead distance $l_d$ (m)")
        ax.set_ylabel("Corridor width $W$ (m)")
        ax.set_title(f"{title}\n($v_{{\\mathrm{{ref}}}} = 0.6$ m/s, 5 tuning seeds)")
        for i in range(len(widths)):
            for j in range(len(lds)):
                val = int(mat[i, j])
                ax.text(j, i, f"{val}/5", ha="center", va="center",
                        color="white" if val >= 4 else "black", fontsize=9, fontweight="bold")
        fig.colorbar(im, ax=ax, label="Goal reaches (/5)")

    fig.suptitle("Experiment B: Pure Pursuit Success Boundary ($W \\times l_d$)", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(OUT_DIR / "phase_heatmap.png", dpi=130)
    plt.close(fig)


def plot_matrix_summary(rows: list[dict]) -> None:
    sub = [r for r in rows if r["split"] == "tuning"]
    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    labels = ["A*", "A* + smooth", "RRT*", "RRT* + smooth"]
    lds = sorted({float(r["lookahead"]) for r in sub})
    x = np.arange(len(planners))
    width = 0.25

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.5), dpi=130)
    colors = ["#2b5c8f", "#2f8f5b", "#d97706"]

    for idx_ld, (ld, col) in enumerate(zip(lds, colors)):
        succ = []
        clear = []
        for p in planners:
            cell = [r for r in sub if r["planner"] == p and float(r["lookahead"]) == ld]
            succ.append(sum(int(r["success"]) for r in cell))
            cvals = [float(r["min_clearance"]) for r in cell if r["min_clearance"]]
            clear.append(min(cvals) if cvals else np.nan)
        offset = (idx_ld - 1) * width
        ax1.bar(x + offset, succ, width, label=f"$l_d = {ld:.1f}$ m", color=col)
        ax2.bar(x + offset, clear, width, label=f"$l_d = {ld:.1f}$ m", color=col)

    ax1.set_xticks(x, labels, rotation=12)
    ax1.set_ylim(0, 5.6)
    ax1.set_ylabel("Goal reaches (/5 tuning seeds)")
    ax1.set_title("Success Rate by Planner & Look-ahead\n($v_{\\mathrm{ref}} = 0.6$ m/s)")
    ax1.legend(title="Look-ahead", fontsize=8)
    ax1.grid(axis="y", alpha=0.3)

    ax2.axhline(0.0, color="#c83538", linestyle="--", linewidth=1.2, label="Collision threshold (0 m)")
    ax2.set_xticks(x, labels, rotation=12)
    ax2.set_ylabel("Minimum obstacle clearance (m)")
    ax2.set_title("Worst-case Clearance Across 5 Tuning Seeds\n($v_{\\mathrm{ref}} = 0.6$ m/s)")
    ax2.legend(fontsize=8)
    ax2.grid(axis="y", alpha=0.3)

    fig.suptitle("Experiment A: Planner $\\times$ Look-ahead Matrix", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(OUT_DIR / "matrix_summary.png", dpi=130)
    plt.close(fig)


def plot_noise_sweep(rows: list[dict]) -> None:
    noises = sorted({float(r["noise_std"]) for r in rows})
    succ_rates = []
    min_clr = []
    med_clr = []
    for sd in noises:
        sub = [r for r in rows if float(r["noise_std"]) == sd]
        succ_rates.append(100.0 * sum(int(r["success"]) for r in sub) / len(sub))
        clrs = [float(r["min_clearance"]) for r in sub if r["min_clearance"]]
        min_clr.append(min(clrs))
        med_clr.append(float(np.median(clrs)))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.2), dpi=130)
    ax1.plot(noises, succ_rates, marker="o", linewidth=2, color="#2b5c8f", label="navigate_replan (A*)")
    ax1.set_xlabel("LiDAR range noise $\\sigma$ (m)")
    ax1.set_ylabel("Goal reach rate (%)")
    ax1.set_ylim(0, 105)
    ax1.set_title("Success Rate vs LiDAR Range Noise\n($l_d = 0.6$ m, $v_{\\mathrm{ref}} = 0.6$ m/s)")
    ax1.grid(alpha=0.3)
    ax1.legend()

    ax2.plot(noises, med_clr, marker="s", linewidth=2, color="#2f8f5b", label="Median min clearance")
    ax2.plot(noises, min_clr, marker="^", linewidth=2, color="#c83538", label="Worst-case min clearance")
    ax2.axhline(0.0, color="black", linestyle="--", linewidth=1.0, label="Collision (0 m)")
    ax2.set_xlabel("LiDAR range noise $\\sigma$ (m)")
    ax2.set_ylabel("Minimum clearance (m)")
    ax2.set_title("Obstacle Clearance vs LiDAR Noise\n($l_d = 0.6$ m, $v_{\\mathrm{ref}} = 0.6$ m/s)")
    ax2.grid(alpha=0.3)
    ax2.legend(fontsize=8)

    fig.suptitle("Bonus: Self-Mapped Replanning Under LiDAR Range Noise", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(OUT_DIR / "noise_sweep.png", dpi=130)
    plt.close(fig)


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    plot_phase_heatmap(read_csv("phase"))
    plot_matrix_summary(read_csv("matrix"))
    plot_noise_sweep(read_csv("noise"))


if __name__ == "__main__":
    main()
