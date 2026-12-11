"""Visualize the two experiment-A tuning runs at 23 m/s and 0.2 s delay.

From src/av/: .venv/bin/python extras/show_delay.py [--mssv 2A202603646]
Always writes figures/delay_stanley_vs_pp.png. The offline viewer figures/delay_stanley_vs_pp.html (~1.8 MB, not
committed) is written only when the AV-SIM bundle av-sim.embed.js is found: pass --embed-js /path/to/it or set
AVSIM_EMBED_JS (this repo does not ship the bundle). Saved results are read-only; nothing else is written.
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

import run_lab
from av_lab.experiments import episode
from avsim.log import validate_log
from avsim.metrics import cross_track
from avsim.show import embed_js_path, viewer_html

LABELS = ["Stanley τ=0,2 s", "pure pursuit τ=0,2 s"]
TITLE = "TN A · 23 m/s, trễ 0,2 s, đường trống"
LIMIT = 500_000


def locate_bundle(explicit):
    """Viewer bundle from --embed-js / AVSIM_EMBED_JS / avsim's own lookup, or None (then only the PNG is made)."""
    if explicit:
        os.environ["AVSIM_EMBED_JS"] = str(Path(explicit).expanduser().resolve(strict=True))
    try:
        return embed_js_path()
    except FileNotFoundError:
        return None


def checked_episode(kind, seed, saved):
    row = episode(kind, seed=seed, delay=0.2, traffic=False, v_set=23.0, record=True)
    matches = [r for r in saved if r["kind"] == kind and float(r["v_set"]) == 23.0
               and float(r["delay"]) == 0.2 and float(r.get("comp_delay") or 0) == 0]
    assert len(matches) == 1, f"Expected one graded delay_sweep.csv row for {kind}"
    old = matches[0]
    assert row["completed"] == bool(int(old["completed"])), (row["completed"], old)
    assert row["reason"] == old["reason"], (row["reason"], old)
    # The CSV writer keeps six significant digits; allow only its rounding error.
    assert abs(row["cte_rms"] - float(old["cte_rms"])) <= 1e-6, (row["cte_rms"], old)
    run = row["_run"]
    cte, _ = cross_track(run["traj"], run["env"].road)
    assert np.isclose(np.sqrt(np.mean(cte ** 2)), row["cte_rms"], rtol=0, atol=1e-12)
    validate_log(run["log"])
    print(f"{kind}: seed={seed}, v_set=23.0 m/s, delay=0.2 s, traffic=False: "
          f"completed={row['completed']}, reason={row['reason']}, "
          f"time={(len(run['traj']) - 1) * run['env'].dt:.2f} s, "
          f"cte_rms={row['cte_rms']:.8f} m [CSV PASS]")
    return row


def plot_runs(rows, target):
    fig, axes = plt.subplots(2, 1, figsize=(10, 6.7), sharex=True, layout="constrained")
    fig.suptitle(TITLE, fontsize=14)
    for row, label, color in zip(rows, LABELS, ("#c83a3a", "#1467a5")):
        run = row["_run"]
        # DriveCourse.trajectory columns: x, y, yaw, v, steer, accel.
        # Time uses the simulator step, not a trajectory column.
        traj = np.asarray(run["traj"])
        times = np.arange(len(traj)) * run["env"].dt
        cte, _ = cross_track(traj, run["env"].road)
        axes[0].plot(times, cte, color=color, lw=1.4, label=label)
        axes[1].plot(times, traj[:, 4], color=color, lw=1.2, label=label)
        if row["reason"] == "off_road":
            # Episode stops on this sample: use the actual terminal time.
            stop = times[-1]
            print(f"Stanley off_road marker: t={stop:.2f} s, "
                  f"nearest-lane offset={cte[-1]:.8f} m, steer={traj[-1, 4]:.8f} rad")
            for ax, values in zip(axes, (cte, traj[:, 4])):
                ax.axvline(stop, color=color, ls=":", lw=1.1, label=f"Stanley off_road: {stop:.2f} s")
                ax.scatter(stop, values[-1], marker="X", s=55, color=color, zorder=5)
    axes[0].axhline(0, color="#6b7280", lw=0.7, ls="--", label="Lane centre")
    axes[0].set(ylabel="d − nearest lane centre (m)",
                title="Lateral offset · v_set=23 m/s, delay=0.2 s, no traffic")
    axes[1].set(ylabel="Steering angle (rad)",
                title="Applied steering · v_set=23 m/s, delay=0.2 s, no traffic")
    for ax in axes:
        ax.set_xlabel("Time (s)")
        ax.grid(alpha=0.2)
        ax.legend(loc="upper left", fontsize=8, ncol=2)
    # cross_track uses the nearest lane, as does the graded metric: changes of
    # nearest lane can produce jumps when Stanley leaves its original lane.
    fig.supxlabel("Offset follows avsim.metrics.cross_track (nearest lane); each trace ends at termination.",
                  fontsize=8)
    for dpi in (130, 110, 90, 72, 55):
        fig.savefig(target, dpi=dpi, facecolor="white", pil_kwargs={"optimize": True})
        if target.stat().st_size < LIMIT:
            break
    else:
        raise RuntimeError(f"PNG exceeds {LIMIT} bytes")
    plt.close(fig)
    print(f"Output: {target.relative_to(ROOT)} ({target.stat().st_size:,} bytes)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mssv", default="2A202603646")
    parser.add_argument("--embed-js", type=Path, help="read-only path to an existing AV-SIM viewer bundle")
    args = parser.parse_args()
    seed = run_lab.seeds_for(run_lab.check_mssv(args.mssv))["tuning"][0]
    with (ROOT / "results" / "delay_sweep.csv").open(newline="", encoding="utf-8") as f:
        saved = list(csv.DictReader(f))
    rows = [checked_episode(kind, seed, saved) for kind in ("stanley", "pure_pursuit")]
    outdir = ROOT / "figures"
    outdir.mkdir(exist_ok=True)
    plot_runs(rows, outdir / "delay_stanley_vs_pp.png")
    bundle = locate_bundle(args.embed_js)
    if bundle is None:
        print("No av-sim.embed.js viewer bundle (not shipped in this repo): skipped the HTML. "
              "Pass --embed-js /path/to/av-sim.embed.js or set AVSIM_EMBED_JS to also write it.")
        return
    print(f"Viewer bundle (read-only): {bundle}")
    logs = [row["_run"]["log"] for row in rows]
    for log, label, row in zip(logs, LABELS, rows):
        log["meta"].update(title=TITLE, label=label)
        if row["reason"] == "off_road":
            time = (len(row["_run"]["traj"]) - 1) * row["_run"]["env"].dt
            log["events"].append({"t": round(time, 3), "label": "Stanley off_road"})
            log["frames"][-1]["hud"]["verdict"] = "OFF ROAD"
        validate_log(log)
    target = outdir / "delay_stanley_vs_pp.html"
    viewer_html(logs[0], target, compare=[logs[1]], labels=LABELS, camera="top", chart=True)
    print(f"Output: {target.relative_to(ROOT)} ({target.stat().st_size:,} bytes; self-contained offline HTML, not committed)")


if __name__ == "__main__":
    main()
