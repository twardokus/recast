# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python sim_metrics.py <harness output dir (containing runs.csv)> [--pair 0 1]

Adds link-level metrics from each run's channel_events.csv to the harness's runs.csv and writes
link_metrics.csv next to it: overall delivery, delivery within the channel map's range, conflict-pair
delivery (both directions and receiver-side for the warned vehicle), missing-cell rates, and the first
BSM the warned vehicle receives from the unsafe one.
"""

import argparse
import csv
import math
from pathlib import Path


def link_metrics(run_dir: Path, pair, max_range_m=250.0):
    a, b = (str(v) for v in pair)
    n = d = n_in = d_in = miss = 0
    pn = pd = pmiss = 0
    rn = rd = 0
    first_t = first_dist = math.nan
    with open(run_dir / "channel_events.csv", newline="") as f:
        for r in csv.DictReader(f):
            ok = r["delivered"] == "1"
            dist = float(r["distance_m"])
            missing = r["detail"].startswith("missing")
            n += 1
            d += ok
            miss += missing
            if dist <= max_range_m:
                n_in += 1
                d_in += ok
            if {r["sender_id"], r["receiver_id"]} == {a, b}:
                pn += 1
                pd += ok
                pmiss += missing
                if r["sender_id"] == b:
                    rn += 1
                    rd += ok
                    if ok and math.isnan(first_t):
                        first_t, first_dist = float(r["time"]), dist
    q = lambda x, y: x / y if y else math.nan
    return {
        "pdr_all": q(d, n),
        "pdr_in_range": q(d_in, n_in),
        "missing_frac_all": q(miss, n),
        "pair_pdr": q(pd, pn),
        "pair_missing_frac": q(pmiss, pn),
        "pair_events": pn,
        f"pair_pdr_{b}to{a}": q(rd, rn),
        f"first_rx_{b}to{a}_time_s": first_t,
        f"first_rx_{b}to{a}_dist_m": first_dist,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("--pair", type=int, nargs=2, default=[0, 1])
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.out_dir / "runs.csv", newline="")))
    out = []
    for row in rows:
        run_dir = args.out_dir / row["result_dir"]
        if not (run_dir / "channel_events.csv").exists():
            continue
        m = link_metrics(run_dir, args.pair)
        out.append({**row, **{f"link.{k}": v for k, v in m.items()}})
    with open(args.out_dir / "link_metrics.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    print(f"wrote {len(out)} runs to {args.out_dir / 'link_metrics.csv'}")


if __name__ == "__main__":
    main()
