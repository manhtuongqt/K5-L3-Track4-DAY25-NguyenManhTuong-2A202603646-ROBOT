"""Figures for the Robot report, drawn only from results/*.csv (run from src/robot/: python figures/plot.py).

phase_heatmap.png  TN B: goals / 5 on the tuning seeds, W x l_d, centre line vs A* path (bonus --astar)
matrix_ld.png      TN A: goals / 5 and median CTE rms vs l_d for each planner (tuning seeds)
Needs matplotlib (not in requirements.txt; only this script uses it).
"""
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "results"


def rows(name):
    with open(RES / f"{name}.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def phase_grid(rs, source):
    goals = defaultdict(int)
    for r in rs:
        if r["split"] == "tuning" and r["path_source"] == source:
            goals[(float(r["width"]), float(r["lookahead"]))] += int(r["success"])
    ws = sorted({k[0] for k in goals})
    lds = sorted({k[1] for k in goals})
    return ws, lds, np.array([[goals[(w, ld)] for ld in lds] for w in ws])


def plot_phase():
    rs = rows("phase")
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), sharey=True)
    for ax, source, title in zip(axes, ("centerline", "astar"), ("Bám tâm hành lang", "Bám đường A* (--astar)")):
        ws, lds, g = phase_grid(rs, source)
        im = ax.imshow(g, origin="lower", cmap="viridis", vmin=0, vmax=5, aspect="auto")
        for i in range(len(ws)):
            for j in range(len(lds)):
                ax.text(j, i, g[i, j], ha="center", va="center", color="white" if g[i, j] < 3 else "black", fontsize=9)
        if source == "centerline":   # hand-fitted boundary l_d* = W - 0.2 m (see report, section 3)
            x = [(w - 0.2 - lds[0]) / (lds[1] - lds[0]) for w in ws]
            ax.plot(x, range(len(ws)), "r--", lw=1.5, label="l_d = W − 0,2 m")
            ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), fontsize=8, frameon=False)
        ax.set_xticks(range(len(lds)), [f"{v:.1f}" for v in lds])
        ax.set_yticks(range(len(ws)), [f"{v:.1f}" for v in ws])
        ax.set_xlabel("Khoảng nhìn trước l_d (m)")
        ax.set_title(title, fontsize=10)
    axes[0].set_ylabel("Bề rộng hành lang W (m)")
    fig.colorbar(im, ax=axes, label="Số lượt tới đích / 5 (seed tuning)")
    fig.suptitle("TN B · tới đích theo W × l_d, v_ref 0,6 m/s, 5 seed tuning", fontsize=11)
    fig.savefig(HERE / "phase_heatmap.png", dpi=110, bbox_inches="tight")
    plt.close(fig)


def plot_matrix():
    rs = [r for r in rows("matrix") if r["split"] == "tuning"]
    planners = ("astar", "astar_smooth", "rrtstar", "rrtstar_smooth")
    labels = {"astar": "A*", "astar_smooth": "A* + làm mượt", "rrtstar": "RRT*", "rrtstar_smooth": "RRT* + làm mượt"}
    lds = sorted({float(r["lookahead"]) for r in rs})
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 4))
    for k, p in enumerate(planners):
        sel = [r for r in rs if r["planner"] == p]
        goals = [sum(int(r["success"]) for r in sel if float(r["lookahead"]) == ld) for ld in lds]
        cte = [float(np.median([float(r["cte_rms"]) for r in sel if float(r["lookahead"]) == ld])) for ld in lds]
        a1.plot(np.array(lds) + 0.012 * (k - 1.5), goals, "o-", label=labels[p])
        a2.plot(lds, cte, "o-", label=labels[p])
    a1.set_xlabel("Khoảng nhìn trước l_d (m)")
    a1.set_ylabel("Số lượt tới đích / 5")
    a1.set_ylim(0, 5.5)
    a1.set_title("Tới đích (phần còn lại là va chạm)", fontsize=10)
    a2.set_xlabel("Khoảng nhìn trước l_d (m)")
    a2.set_ylabel("CTE rms trung vị (m)")
    a2.set_title("Sai số bám đường", fontsize=10)
    for ax in (a1, a2):
        ax.set_xticks(lds)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle("TN A · planner × l_d, v_ref 0,6 m/s, 5 phòng tuning", fontsize=11)
    fig.savefig(HERE / "matrix_ld.png", dpi=110, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    plot_phase()
    plot_matrix()
    for p in sorted(HERE.glob("*.png")):
        print(p.name, p.stat().st_size // 1024, "KB")
