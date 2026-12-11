#!/usr/bin/env python3
"""Compare two runs of the same benchmark (same seed) scenario by scenario.

    python3 scripts/compare_runs.py results/raw/results.csv results/raw/repeat_seed42.csv \
        --out results/repeat/comparison.md

For each (world, controller) it reports the success count in each run, how many scenarios
changed outcome between the runs, and how much the time to goal moved on scenarios that
succeeded both times. Success uses the same definition as analyze.py.
"""
import argparse
import os
import sys

import pandas as pd

sys.path.insert(0, os.path.dirname(__file__))
from analyze import LABEL, ORDER, SUCCESS_RADIUS_M  # noqa: E402

KEY = ["world", "controller", "scenario"]


def load(path: str) -> pd.DataFrame:
    df = pd.read_csv(path)
    df["success"] = ((df.status == "succeeded") & (df.final_err <= SUCCESS_RADIUS_M)).astype(int)
    return df[KEY + ["seed", "success", "time_s"]]


def compare(a: pd.DataFrame, b: pd.DataFrame) -> pd.DataFrame:
    m = a.merge(b, on=KEY + ["seed"], suffixes=("_a", "_b"))
    rows = []
    for (world, ctrl), g in m.groupby(["world", "controller"]):
        both = g[(g.success_a == 1) & (g.success_b == 1)]
        dt = (both.time_s_a - both.time_s_b).abs()
        rows.append({
            "world": world, "controller": ctrl, "scenarios": len(g),
            "success_a": int(g.success_a.sum()), "success_b": int(g.success_b.sum()),
            "outcome_flips": int((g.success_a != g.success_b).sum()),
            "time_diff_median_s": dt.median(), "time_diff_max_s": dt.max(),
            "time_within_2s_%": 100 * (dt <= 2.0).mean() if len(dt) else float("nan"),
        })
    out = pd.DataFrame(rows)
    out["order"] = out.controller.map({c: i for i, c in enumerate(ORDER)}).fillna(99)
    return out.sort_values(["world", "order"]).drop(columns="order")


def to_markdown(s: pd.DataFrame) -> str:
    lines = ["| World | Controller | Successes, run A | Successes, run B | Scenarios that changed outcome "
             "| Median time difference | Largest time difference |",
             "|---|---|---:|---:|---:|---:|---:|"]
    for _, r in s.iterrows():
        lines.append(f"| {r.world} | {LABEL.get(r.controller, r.controller)} "
                     f"| {r.success_a}/{r.scenarios} | {r.success_b}/{r.scenarios} | {r.outcome_flips} "
                     f"| {r.time_diff_median_s:.1f} s | {r.time_diff_max_s:.1f} s |")
    total = int(s.outcome_flips.sum())
    lines.append(f"\n{total} of {int(s.scenarios.sum())} scenario runs changed outcome between the two runs.")
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_a")
    ap.add_argument("run_b")
    ap.add_argument("--out", default="results/repeat/comparison.md")
    args = ap.parse_args()
    s = compare(load(args.run_a), load(args.run_b))
    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    s.round(3).to_csv(os.path.splitext(args.out)[0] + ".csv", index=False)
    md = to_markdown(s)
    with open(args.out, "w") as f:
        f.write(md)
    print(md)


if __name__ == "__main__":
    main()
