# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python analyze_sim.py <harness output dir with link_metrics.csv> [--out <dir>]

Paired comparison (same scenario and seed) of every perturbed-map arm with the baseline-map arm: change in
conflict-pair delivery (unsafe -> warned vehicle), pair minimum distance, first-reception distance and collisions,
pooled by perturbation type and level, over all scenarios and per scenario.
"""

import argparse
import csv
from pathlib import Path

import numpy as np

from analyze import group_of

METRICS = {
    "pair_pdr": "link.pair_pdr_1to0",
    "pair_min_distance_m": "pair_min_distance",
    "first_rx_dist_m": "link.first_rx_1to0_dist_m",
    "collision": "pair_collision",
    "pdr_in_range": "link.pdr_in_range",
}


def f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return np.nan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sim_dir", type=Path)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    out = a.out or a.sim_dir
    rows = list(csv.DictReader(open(a.sim_dir / "link_metrics.csv", newline="")))
    base = {(r["scenario"], r["seed"]): r for r in rows if r["variant"] == "baseline"}
    per_run, pooled = [], {}
    for r in rows:
        if r["variant"] in ("baseline",):
            continue
        b = base.get((r["scenario"], r["seed"]))
        if b is None:
            continue
        d = {k: f(r[c]) - f(b[c]) for k, c in METRICS.items()}
        g = (
            ("free-space map", "-")
            if r["variant"] == "freespace"
            else group_of(r["variant"])
        )
        per_run.append(
            {
                "scenario": r["scenario"],
                "seed": r["seed"],
                "variant": r["variant"],
                "type": g[0],
                "level": g[1],
                **{f"base_{k}": f(b[c]) for k, c in METRICS.items()},
                **{f"d_{k}": v for k, v in d.items()},
            }
        )
        pooled.setdefault((g[0], g[1], "all"), []).append(d)
        pooled.setdefault((g[0], g[1], r["scenario"]), []).append(d)
    with open(out / "sim_paired.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(per_run[0].keys()))
        w.writeheader()
        w.writerows(per_run)
    summary = []
    for (t, lvl, sc), ds in sorted(pooled.items()):
        row = {"type": t, "level": lvl, "scenario": sc, "runs": len(ds)}
        for k in METRICS:
            v = np.array([d[k] for d in ds], float)
            v = v[np.isfinite(v)]
            row[f"d_{k}_mean"] = float(v.mean()) if len(v) else np.nan
            row[f"d_{k}_p5"] = float(np.percentile(v, 5)) if len(v) else np.nan
            row[f"d_{k}_p95"] = float(np.percentile(v, 95)) if len(v) else np.nan
            row[f"frac_runs_changed_{k}"] = (
                float(np.mean(np.abs(v) > 1e-9)) if len(v) else np.nan
            )
        summary.append(row)
    with open(out / "sim_pooled.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(summary[0].keys()))
        w.writeheader()
        w.writerows(summary)
    print(
        f"{len(per_run)} paired runs, {len(summary)} groups -> {out / 'sim_pooled.csv'}"
    )


if __name__ == "__main__":
    main()
