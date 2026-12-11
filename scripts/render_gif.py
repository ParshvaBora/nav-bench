#!/usr/bin/env python3
"""Render recorded runs (trace JSON from scenario_runner) as a side-by-side GIF.

    python3 scripts/render_gif.py results/traces/dwb_dynamic_003.json \
        results/traces/rpp_dynamic_003.json results/traces/mppi_dynamic_003.json \
        --out docs/demo.gif

Everything drawn comes from the logged run: ground-truth robot pose, the
global plan Nav2 produced, the walkers' true positions and the lidar returns.
"""
import argparse
import bisect
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "nav_bench"))
from nav_bench import world_spec as ws  # noqa: E402

LABEL = {"dwb": "DWB", "rpp": "Regulated Pure Pursuit", "mppi": "MPPI", "arc": "Arc Pursuit (ours)"}


def at(series, t):
    """Latest sample in [[t, ...], ...] with time <= t."""
    if not series:
        return None
    i = bisect.bisect_right([s[0] for s in series], t) - 1
    return series[max(i, 0)]


def draw_static(ax):
    for b in ws.walls():
        ax.add_patch(Rectangle((b.cx - b.sx / 2, b.cy - b.sy / 2), b.sx, b.sy, color="#555"))
    for b in ws.SHELVES:
        ax.add_patch(Rectangle((b.cx - b.sx / 2, b.cy - b.sy / 2), b.sx, b.sy,
                               color="#3b6fb6" if b.name.startswith("shelf") else "#8a6d3b"))
    ax.set_xlim(-ws.X_HALF - 0.4, ws.X_HALF + 0.4)
    ax.set_ylim(-ws.Y_HALF - 0.4, ws.Y_HALF + 0.4)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("traces", nargs="+")
    ap.add_argument("--out", default="docs/demo.gif")
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--speed", type=float, default=4.0, help="playback speed vs sim time")
    ap.add_argument("--max-seconds", type=float, default=90.0)
    args = ap.parse_args()
    traces = [json.load(open(p)) for p in args.traces]
    t_end = min(max(tr["time_s"] for tr in traces), args.max_seconds)
    dt = args.speed / args.fps
    n_frames = int(t_end / dt) + args.fps  # hold the last frame ~1 s

    # four controllers -> 2 x 2 grid, otherwise one row
    rows, cols = (2, 2) if len(traces) == 4 else (1, len(traces))
    fig, axes = plt.subplots(rows, cols, figsize=(4.6 * cols, 3.4 * rows), squeeze=False)
    axes = list(axes.flat)
    artists = []
    for ax, tr in zip(axes, traces):
        draw_static(ax)
        if tr["plan"]:
            px, py = zip(*tr["plan"])
            ax.plot(px, py, "--", color="#999", lw=1)
        ax.plot(*tr["start"], "o", color="#2a9d8f", ms=6)
        ax.plot(*tr["goal"], "*", color="#e63946", ms=13)
        path_line, = ax.plot([], [], color="#2a9d8f", lw=2)
        scan = ax.scatter([], [], s=2, color="#e76f51")
        robot = Circle((0, 0), 0.22, color="#264653", zorder=5)
        ax.add_patch(robot)
        walkers = [Circle((99, 99), w.radius, color="#f4a261", zorder=4) for w in ws.WALKERS]
        for c in walkers:
            ax.add_patch(c)
        title = ax.set_title("", fontsize=10)
        artists.append((tr, path_line, scan, robot, walkers, title))
    fig.tight_layout()

    def update(i):
        t = min(i * dt, t_end)
        for tr, path_line, scan, robot, walkers, title in artists:
            pts = [p for p in tr["robot"] if p[0] <= t]
            if pts:
                path_line.set_data([p[1] for p in pts], [p[2] for p in pts])
                robot.center = (pts[-1][1], pts[-1][2])
            s = at(tr["scan"], t)
            if s and s[1]:
                scan.set_offsets(s[1])
            w = at(tr["walkers"], t)
            if w:
                for c, xy in zip(walkers, w[1:]):
                    c.center = tuple(xy)
            done = t >= tr["time_s"]
            status = tr["status"] if done else "driving"
            title.set_text(f"{LABEL.get(tr['controller'], tr['controller'])}   "
                           f"t = {min(t, tr['time_s']):4.1f} s   [{status}]")
        return []

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    FuncAnimation(fig, update, frames=n_frames).save(args.out, writer=PillowWriter(fps=args.fps))
    print("wrote", args.out, f"({n_frames} frames)")


if __name__ == "__main__":
    main()
