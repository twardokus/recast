#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Paired comparison of experiment arms against a reference arm.

Usage:
    python3 experiments/compare_arms.py results/experiments/<name> [--reference non_responsive]
        [--metrics pair_min_distance pair_min_dca ...]

Runs are paired by (scenario, sweep point, seed): every arm sees the same
scenario and seed as the reference, so the per-run difference isolates the arm.
For each arm and metric this reports:
  - the mean of each arm (pooled over scenarios and seeds),
  - the mean paired difference (arm - reference) with a 95% CI computed over
    scenario means (each scenario counts once, as in a per-scenario figure),
  - how many scenarios improved, worsened, or were unchanged on average.

Writes <experiment>/comparison.csv and prints a table.
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_experiments import ci95  # noqa: E402

DEFAULT_METRICS = [
    "pair_min_distance",
    "pair_min_dca",
    "pair_min_tca",
    "pair_critical_exposure_s",
    "pair_collision",
    "meta.emergency_brake_events",
    "meta.collisions",
    "meta.alerts_issued",
    "meta.alert_brakes",
]

# For these metrics a larger value is safer; for the rest, smaller is safer.
HIGHER_IS_SAFER = {"pair_min_distance", "pair_min_dca", "pair_min_tca"}


def to_float(value: str) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("experiment", type=Path)
    parser.add_argument("--reference", default="non_responsive")
    parser.add_argument("--metrics", nargs="+", default=DEFAULT_METRICS)
    args = parser.parse_args()

    with (args.experiment / "runs.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit("runs.csv is empty")
    param_keys = [k for k in rows[0] if k.startswith("param.")]

    def key(row: dict) -> tuple:
        return (row["scenario"], *[row[k] for k in param_keys], row["seed"])

    by_arm: dict[str, dict[tuple, dict]] = defaultdict(dict)
    for row in rows:
        by_arm[row["variant"]][key(row)] = row
    if args.reference not in by_arm:
        raise SystemExit(f"reference arm '{args.reference}' not found; arms: {sorted(by_arm)}")
    reference = by_arm[args.reference]

    out_rows = []
    for arm in sorted(by_arm):
        for metric in args.metrics:
            arm_values = [to_float(r.get(metric, "")) for r in by_arm[arm].values()]
            arm_values = [v for v in arm_values if math.isfinite(v)]
            if not arm_values:
                continue
            per_scenario: dict[str, list[float]] = defaultdict(list)
            for k, row in by_arm[arm].items():
                if k not in reference:
                    continue
                a, r = to_float(row.get(metric, "")), to_float(reference[k].get(metric, ""))
                if math.isfinite(a) and math.isfinite(r):
                    per_scenario[k[0]].append(a - r)
            scenario_means = [statistics.fmean(v) for v in per_scenario.values() if v]
            diff_mean, _, diff_ci = ci95(scenario_means) if scenario_means else (math.nan, math.nan, math.nan)
            sign = 1.0 if metric in HIGHER_IS_SAFER else -1.0
            improved = sum(1 for d in scenario_means if sign * d > 1e-9)
            worsened = sum(1 for d in scenario_means if sign * d < -1e-9)
            out_rows.append({
                "arm": arm,
                "metric": metric,
                "arm_mean": statistics.fmean(arm_values),
                "diff_vs_reference": diff_mean,
                "diff_ci95": diff_ci,
                "scenarios": len(scenario_means),
                "scenarios_safer": improved,
                "scenarios_less_safe": worsened,
                "runs": len(arm_values),
            })

    out = args.experiment / "comparison.csv"
    with out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(out_rows[0].keys()))
        writer.writeheader()
        writer.writerows(out_rows)

    print(f"Reference arm: {args.reference}  (differences: arm - reference, 95% CI over scenario means)")
    print(f"{'arm':16} {'metric':30} {'arm mean':>10} {'diff':>9} {'±ci95':>8} {'safer/worse/n':>15}")
    for r in out_rows:
        print(f"{r['arm']:16} {r['metric']:30} {r['arm_mean']:10.3f} {r['diff_vs_reference']:9.3f} "
              f"{r['diff_ci95']:8.3f} {r['scenarios_safer']:>5}/{r['scenarios_less_safe']}/{r['scenarios']}")
    print(f"Wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
