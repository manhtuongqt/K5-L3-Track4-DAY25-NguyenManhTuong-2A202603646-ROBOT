"""Visualize four saved tuning runs without changing graded artifacts.

From src/robot/: .venv/bin/python extras/show_run.py [--scene start|corridor] [--gif]
Only figures/run_{start,corridor}.png and optional figures/run_start.gif are written.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import tempfile
from pathlib import Path

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ.setdefault("MPLCONFIGDIR", str(Path(tempfile.gettempdir()) / "labviz-mpl"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch
from PIL import Image

import run_all
from robot_lab import world as W
from robot_lab.experiments import plan
from robot_lab.solution import navigate

LIMIT = 500_000  # decimal KB, also stricter than 500 KiB
BLUE = "#1467a5"


def checked_run(world, path, ld, seed, scene):
    out = navigate(world, path, lookahead=ld, v_ref=0.6)
    xy = np.asarray(out["traj"])[:, :2]
    metrics = {"status": out["status"], "time": round((len(xy) - 1) * W.DT, 10),
               "cte_max": float(W.dist_to_polyline(xy, path).max()),
               "min_clearance": float((world.sdf(xy) - W.ROBOT_RADIUS).min())}
    filename = "matrix.csv" if scene == "start" else "phase.csv"
    with (ROOT / "results" / filename).open(newline="", encoding="utf-8") as f:
        matches = [r for r in csv.DictReader(f)
                   if r["split"] == "tuning" and int(r["seed"]) == seed
                   and float(r["lookahead"]) == ld and float(r["v_ref"]) == 0.6
                   and (r["planner"] == "astar_smooth" if scene == "start" else
                        r["path_source"] == "centerline" and float(r["width"]) == 1.2)]
    assert len(matches) == 1, f"Expected one graded {filename} row: {seed=}, {ld=}"
    saved = matches[0]
    assert metrics["status"] == saved["status"], (metrics, saved)
    assert metrics["time"] == float(saved["time"]), (metrics, saved)
    for key in ("cte_max", "min_clearance"):
        assert abs(metrics[key] - float(saved[key])) <= 1e-4, (key, metrics, saved)
    print(f"{scene}: seed={seed}, l_d={ld:.1f} m, v_ref=0.6 m/s: "
          f"status={metrics['status']}, time={metrics['time']:.2f} s, "
          f"cte_max={metrics['cte_max']:.8f} m, "
          f"min_clearance={metrics['min_clearance']:.8f} m [CSV PASS]")
    return {**out, **metrics, "ld": ld}


def background(world):
    spec, occ = W.map_grid(world, 0.05, 0.25)
    xmin, ymin, xmax, ymax = world.bounds
    x = np.linspace(xmin, xmax, int(np.ceil((xmax - xmin) / 0.025)) + 1)
    y = np.linspace(ymin, ymax, int(np.ceil((ymax - ymin) / 0.025)) + 1)
    xx, yy = np.meshgrid(x, y)
    solid = world.sdf(np.c_[xx.ravel(), yy.ravel()]).reshape(xx.shape) <= 0
    extent = (spec.x0, spec.x0 + spec.nx * spec.res,
              spec.y0, spec.y0 + spec.ny * spec.res)
    return solid, (xmin, xmax, ymin, ymax), occ.T, extent


def base(ax, world, path, bg, title, limits=None):
    solid, bounds, occ, extent = bg
    ax.imshow(np.ma.masked_where(~occ, occ), origin="lower", extent=extent,
              cmap=matplotlib.colors.ListedColormap(["#b7c9dc"]), alpha=0.42,
              interpolation="nearest", zorder=0)
    ax.imshow(np.ma.masked_where(~solid, solid), origin="lower", extent=bounds,
              cmap=matplotlib.colors.ListedColormap(["#626b73"]),
              interpolation="nearest", zorder=1)
    ax.plot(path[:, 0], path[:, 1], "--", color="#e89912", lw=1.8, label="Reference path", zorder=3)
    x, y, yaw = world.start
    ax.scatter(x, y, marker="o", s=28, facecolors="white", edgecolors="#6844a0", zorder=6)
    ax.arrow(x, y, 0.45 * np.cos(yaw), 0.45 * np.sin(yaw), width=0.025,
             head_width=0.14, length_includes_head=True, color="#6844a0", zorder=7)
    ax.scatter(*world.goal, marker="*", s=150, color="#208943", edgecolors="white", zorder=6)
    ax.set(xlabel="x (m)", ylabel="y (m)", title=title, aspect="equal")
    ax.set_xlim(*(limits[:2] if limits else bounds[:2]))
    ax.set_ylim(*(limits[2:] if limits else bounds[2:]))
    ax.grid(alpha=0.12)


def legend(ax, end_status=None, moving=False):
    handles = [Patch(facecolor="#626b73", label="Obstacle: SDF ≤ 0"),
               Patch(facecolor="#dce5ee", label="Grid: inflate 0.25 m"),
               Line2D([], [], color="#e89912", ls="--", label="Reference path"),
               Line2D([], [], color=BLUE, label="Robot trajectory"),
               Line2D([], [], marker="o", color=BLUE, markerfacecolor="none", ls="none",
                      label="Robot body" if moving else "Body every 0.5 s"),
               Line2D([], [], marker=">", color="#6844a0", ls="none", label="Start heading"),
               Line2D([], [], marker="*", color="#208943", ls="none", label="Goal")]
    if end_status:
        handles.append(Line2D([], [], marker="X" if end_status == "collision" else "o",
                              color="#d22f32" if end_status == "collision" else "#208943",
                              ls="none", label="Collision" if end_status == "collision" else "Reached goal"))
    ax.legend(handles=handles, fontsize=6.5, ncol=2, loc="upper right", framealpha=0.92)


def trajectory(ax, run, cutoff=None):
    traj = np.asarray(run["traj"])
    n = len(traj) if cutoff is None else min(len(traj), int(round(cutoff / W.DT)) + 1)
    ax.plot(traj[:n, 0], traj[:n, 1], color=BLUE, lw=1.6, zorder=4)
    for state in traj[:n:round(0.5 / W.DT)]:
        ax.add_patch(Circle(state[:2], W.ROBOT_RADIUS, facecolor=BLUE,
                            edgecolor=BLUE, alpha=0.16, lw=0.8, zorder=4))
    if n == len(traj):
        collision = run["status"] == "collision"
        ax.scatter(*traj[-1, :2], marker="X" if collision else "o", s=65,
                   color="#d22f32" if collision else "#208943", edgecolors="white", zorder=8)


def small_png(fig, path):
    for dpi in (135, 110, 90, 72, 55):
        fig.savefig(path, dpi=dpi, facecolor="white", pil_kwargs={"optimize": True})
        if path.stat().st_size < LIMIT:
            print(f"Output: {path.relative_to(ROOT)} ({path.stat().st_size:,} bytes)")
            return
    raise RuntimeError(f"Image exceeds {LIMIT} bytes: {path}")


def start_limits(runs, seconds=3.0):
    xy = np.vstack([r["traj"][:int(round(seconds / W.DT)) + 1, :2] for r in runs])
    center = (xy.min(0) + xy.max(0)) / 2
    half = max(1.15, float(np.ptp(xy, axis=0).max() / 2 + 0.55))
    return (center[0] - half, center[0] + half, center[1] - half, center[1] + half)


def static_figure(scene, world, path, runs, bg, seed, outdir):
    fig, axes = plt.subplots(2 if scene == "start" else 1, 2,
                             figsize=(12, 11 if scene == "start" else 6), squeeze=False,
                             layout="constrained")
    condition = "astar_smooth" if scene == "start" else "centre line, W=1.2 m"
    fig.suptitle(f"{scene.capitalize()} · {condition} · v_ref=0.6 m/s · delay=0 s\n"
                 f"Tuning seed {seed} · metrics checked against saved CSV", fontsize=13)
    for j, run in enumerate(runs):
        title = f"l_d={run['ld']:.1f} m, v_ref=0.6 m/s · {run['status']} at {run['time']:.2f} s"
        base(axes[0, j], world, path, bg, title)
        trajectory(axes[0, j], run)
        legend(axes[0, j], run["status"])
        if scene == "start":
            base(axes[1, j], world, path, bg, f"First 3 s · l_d={run['ld']:.1f} m, v_ref=0.6 m/s",
                 start_limits(runs))
            trajectory(axes[1, j], run, cutoff=3.0)
            legend(axes[1, j], run["status"] if run["time"] <= 3 else None)
    small_png(fig, outdir / f"run_{scene}.png")
    plt.close(fig)


def start_gif(world, path, runs, bg, outdir):
    fig, axes = plt.subplots(1, 2, figsize=(10, 5.2), dpi=80, layout="constrained")
    clock = fig.suptitle("Start · v_ref=0.6 m/s · delay=0 s · t=0.00 s")
    artists = []
    for ax, run in zip(axes, runs):
        base(ax, world, path, bg, f"l_d={run['ld']:.1f} m, v_ref=0.6 m/s", start_limits(runs, 4))
        legend(ax, moving=True)
        trail, = ax.plot([], [], color=BLUE, lw=1.6, zorder=4)
        body = Circle(world.start[:2], W.ROBOT_RADIUS, color=BLUE, alpha=0.6, zorder=6)
        ax.add_patch(body)
        heading, = ax.plot([], [], color="#10283d", lw=2, marker=">", markevery=[1], zorder=7)
        status = ax.text(0.02, 0.02, "", transform=ax.transAxes, fontsize=9, color=BLUE)
        artists.append((trail, body, heading, status))
    frames = []
    # 0.1 s stride = 10 fps; hold the last 4 s frame for another 0.5 s.
    for t in list(np.arange(0, 4.01, 0.1)) + [4.0] * 5:
        clock.set_text(f"Start · v_ref=0.6 m/s · delay=0 s · t={t:.2f} s")
        for run, (trail, body, heading, status) in zip(runs, artists):
            traj = run["traj"]
            k = min(int(round(t / W.DT)), len(traj) - 1)
            x, y, yaw = traj[k, :3]
            trail.set_data(traj[:k + 1, 0], traj[:k + 1, 1])
            body.center = (x, y)
            stopped = t >= run["time"]
            color = ("#d22f32" if run["status"] == "collision" else "#208943") if stopped else BLUE
            body.set_color(color)
            heading.set_data([x, x + W.ROBOT_RADIUS * np.cos(yaw)],
                             [y, y + W.ROBOT_RADIUS * np.sin(yaw)])
            status.set_text(f"{run['status']} at {run['time']:.2f} s" if stopped else "Following path")
            status.set_color(color)
        fig.canvas.draw()
        frames.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()))
    target = outdir / "run_start.gif"
    for scale, colors in ((1.0, 96), (0.85, 64), (0.7, 48), (0.55, 32)):
        reduced = [im.resize((int(im.width * scale), int(im.height * scale)), Image.Resampling.LANCZOS)
                   .quantize(colors=colors) for im in frames]
        reduced[0].save(target, save_all=True, append_images=reduced[1:], duration=100,
                        loop=0, optimize=True, disposal=1)
        if target.stat().st_size < LIMIT:
            print(f"Output: {target.relative_to(ROOT)} ({target.stat().st_size:,} bytes; 10 fps, 0–4 s + hold)")
            break
    else:
        raise RuntimeError(f"GIF exceeds {LIMIT} bytes")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mssv", default="2A202603646")
    parser.add_argument("--scene", choices=("both", "start", "corridor"), default="both")
    parser.add_argument("--gif", action="store_true", help="also animate the first 4 s of the start scene")
    args = parser.parse_args()
    seeds = run_all.seeds_for(run_all.check_mssv(args.mssv))["tuning"]
    outdir = ROOT / "figures"
    outdir.mkdir(exist_ok=True)
    scenes = ("start", "corridor") if args.scene == "both" else (args.scene,)
    # --gif always requests the start scene, even alongside --scene corridor.
    if args.gif and "start" not in scenes:
        scenes = ("start",) + scenes
    for scene in scenes:
        seed = seeds[1 if scene == "start" else 3]
        if scene == "start":
            world = W.random_world(seed)
            path, _ = plan(world, "astar_smooth", seed)
            assert path is not None, "astar_smooth did not find a path"
            lookaheads = (0.3, 0.6)
        else:
            world = W.corridor_world(seed, 1.2)
            path = world.centerline.copy()
            path[0], path[-1] = world.start[:2], world.goal
            lookaheads = (0.4, 1.2)
        runs = [checked_run(world, path, ld, seed, scene) for ld in lookaheads]
        bg = background(world)
        static_figure(scene, world, path, runs, bg, seed, outdir)
        if scene == "start" and args.gif:
            start_gif(world, path, runs, bg, outdir)


if __name__ == "__main__":
    main()
