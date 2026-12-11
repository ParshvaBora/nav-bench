#!/usr/bin/env python3
"""Turn results/raw/*.csv into the README results table and plots.

    python3 scripts/analyze.py results/raw/results.csv --out results

Writes results/summary.md (markdown table), results/summary.csv and PNG plots.
Every number comes from the CSV rows logged by scenario_runner.
"""
import argparse
import os

import matplotlib
import pandas as pd

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ORDER = ["dwb", "rpp", "mppi", "arc"]
# A run counts as a success when Nav2 reports SUCCEEDED *and* the robot's true
# (Gazebo) position is within this distance of the goal: Nav2's 0.25 m goal
# tolerance is checked against AMCL's estimate, so allow for localisation error.
SUCCESS_RADIUS_M = 0.5
LABEL = {"dwb": "DWB", "rpp": "RPP", "mppi": "MPPI", "arc": "Arc Pursuit (ours, C++)"}
SHORT = {"arc": "Arc (ours)"}  # plot tick labels


def wilson(k: int, n: int, z: float = 1.96):
    """95% Wilson interval for a success rate (sensible for small n)."""
    if n == 0:
        return float("nan"), float("nan")
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * ((p * (1 - p) / n + z * z / (4 * n * n)) ** 0.5) / d
    return c - h, c + h


def summarise(df: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for (world, ctrl), g in df.groupby(["world", "controller"]):
        ok = g[g.success == 1]
        lo, hi = wilson(int(g.success.sum()), len(g))
        rows.append({
            "world": world, "controller": ctrl, "runs": len(g),
            "success_%": 100 * g.success.mean(), "ci_lo": 100 * lo, "ci_hi": 100 * hi,
            "time_s_median": ok.time_s.median(),
            "path_ratio_median": ok.path_ratio.median(),
            "min_clear_m_median": g.min_clear.median(),
            "contacts_total": int(g.contacts.sum()),
            "runs_with_contact_%": 100 * (g.contacts > 0).mean(),
            "runs_touching_person_%": (100 * (g.walker_contacts > 0).mean()
                                       if world == "dynamic" and "walker_contacts" in g else float("nan")),
            "walker_gap_m_median": (g.min_walker_dist.median()
                                    if world == "dynamic" and "min_walker_dist" in g else float("nan")),
            "false_nav2_success": int(((g.status == "succeeded") & (g.success == 0)).sum()),
            "rms_lin_acc": ok.rms_lin_acc.median(),
            "rms_ang_acc": ok.rms_ang_acc.median(),
            "cpu_%_median": g.cpu_pct.median(),
            "recoveries_mean": g.recoveries.mean(),
        })
    out = pd.DataFrame(rows)
    out["order"] = out.controller.map({c: i for i, c in enumerate(ORDER)}).fillna(99)
    return out.sort_values(["world", "order"]).drop(columns="order")


def to_markdown(s: pd.DataFrame) -> str:
    lines = []
    for world, g in s.groupby("world", sort=False):
        dyn = world == "dynamic"
        lines.append(f"\n**{world} world** ({'4 walking people' if dyn else 'shelves only'})\n")
        lines.append("| Controller | Runs | Success (95% CI) | Median time to goal | Path / straight line "
                     "| Median min clearance | Runs within 3 cm |"
                     + (" Median closest pass to a person | Runs touching a person |" if dyn else "")
                     + " RMS ang. accel | Controller CPU |")
        lines.append("|---|---:|---:|---:|---:|---:|---:|" + ("---:|---:|" if dyn else "") + "---:|---:|")
        for _, r in g.iterrows():
            lines.append(
                f"| {LABEL.get(r.controller, r.controller)} | {r.runs} "
                f"| **{r['success_%']:.0f}%** ({r.ci_lo:.0f}–{r.ci_hi:.0f}) "
                f"| {r.time_s_median:.1f} s | {r.path_ratio_median:.2f} "
                f"| {r.min_clear_m_median:.2f} m | {r['runs_with_contact_%']:.0f}% "
                + (f"| {r.walker_gap_m_median:.2f} m | {r['runs_touching_person_%']:.0f}% " if dyn else "")
                + f"| {r.rms_ang_acc:.2f} rad/s² | {r['cpu_%_median']:.0f}% |")
    return "\n".join(lines) + "\n"


def plots(df: pd.DataFrame, s: pd.DataFrame, out: str):
    worlds = list(s.world.unique())
    present = set(df.controller)
    ctrls = [c for c in ORDER if c in present] + sorted(present - set(ORDER))
    colors = {"dwb": "#4C78A8", "rpp": "#F58518", "mppi": "#54A24B", "arc": "#B279A2"}

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    width = 0.8 / max(len(worlds), 1)
    for wi, world in enumerate(worlds):
        g = s[s.world == world].set_index("controller")
        xs = [i + wi * width for i in range(len(ctrls))]
        vals = [g.loc[c, "success_%"] if c in g.index else 0 for c in ctrls]
        err_lo = [vals[i] - (g.loc[c, "ci_lo"] if c in g.index else 0) for i, c in enumerate(ctrls)]
        err_hi = [(g.loc[c, "ci_hi"] if c in g.index else 0) - vals[i] for i, c in enumerate(ctrls)]
        axes[0].bar(xs, vals, width, yerr=[err_lo, err_hi], capsize=3,
                    label=world, alpha=0.9 if world == "dynamic" else 0.5,
                    color=[colors.get(c, "gray") for c in ctrls])
    axes[0].set_xticks([i + width * (len(worlds) - 1) / 2 for i in range(len(ctrls))])
    axes[0].set_xticklabels([SHORT.get(c, LABEL.get(c, c)) for c in ctrls])
    axes[0].set_ylabel("success rate (%)")
    axes[0].set_ylim(0, 105)
    axes[0].set_title("Success (light = static, dark = dynamic)")

    for ax, col, title in ((axes[1], "time_s", "Time to goal, successful runs (s)"),
                           (axes[2], "min_clear", "Closest approach to anything (m)")):
        data, labels, keys = [], [], []
        for world in worlds:
            for c in ctrls:
                sub = df[(df.world == world) & (df.controller == c)]
                if col == "time_s":
                    sub = sub[sub.success == 1]
                if len(sub):
                    data.append(sub[col].dropna().values)
                    labels.append(f"{SHORT.get(c, LABEL.get(c, c))}\n{world}")
                    keys.append(c)
        if data:
            bp = ax.boxplot(data, patch_artist=True)
            ax.set_xticks(range(1, len(labels) + 1), labels, fontsize=8)
            for patch, key in zip(bp["boxes"], keys):
                patch.set_facecolor(colors.get(key, "gray"))
                patch.set_alpha(0.7)
        ax.set_title(title)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "results.png"), dpi=130)
    print("wrote", os.path.join(out, "results.png"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--out", default="results")
    args = ap.parse_args()
    df = pd.concat([pd.read_csv(p) for p in args.csv], ignore_index=True)
    df["success"] = ((df.status == "succeeded") & (df.final_err <= SUCCESS_RADIUS_M)).astype(int)
    os.makedirs(args.out, exist_ok=True)
    s = summarise(df)
    s.round(3).to_csv(os.path.join(args.out, "summary.csv"), index=False)
    md = to_markdown(s)
    with open(os.path.join(args.out, "summary.md"), "w") as f:
        f.write(md)
    print(md)
    plots(df, s, args.out)


if __name__ == "__main__":
    main()
