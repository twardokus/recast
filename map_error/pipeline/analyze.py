# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python analyze.py <junction_dir> [--scenarios C10 C12 ...] [--cm cm] [--out <dir>]

Per-link received-power change of every perturbed scene relative to the unperturbed baseline, pooled by
perturbation type and level: median and 5th-95th percentile, share of links changing by > 1 / > 3 dB, and share
of links whose delivery flips at the receiver sensitivity. Computed for all map links (<= 250 m) and for the
conflict links (both endpoints on the two conflicting approaches, within 150 m of the junction).
RSS is floored at -120 dBm so that links without any path stay comparable.
"""

import argparse
import csv
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SCEN = HERE.parents[1] / "scenarios/mined/rit"
TX_DBM = 22.0
FLOOR_DBM = -120.0
SENS_DBM = -90.0
CONFLICT_RADIUS_M = 150.0


def group_of(name):
    rules = [
        (r"remove_(\d+)_s\d+", lambda m: ("missing buildings", f"{m[1]}%")),
        (
            r"height_bias_([mp])(\d+)",
            lambda m: ("height bias (all)", f"{'-' if m[1] == 'm' else '+'}{m[2]}%"),
        ),
        (r"height_noise_(\d+)_s\d+", lambda m: ("height noise (each)", f"+-{m[1]}%")),
        (r"shift_(\d)m_s\d+", lambda m: ("footprint shift", f"{m[1]} m")),
        (
            r"scale_bias_([mp])(\d+)",
            lambda m: (
                "footprint scale (all)",
                f"{'-' if m[1] == 'm' else '+'}{m[2]}%",
            ),
        ),
        (r"scale_noise_(\d+)_s\d+", lambda m: ("footprint scale noise", f"+-{m[1]}%")),
        (r"material_all_(\w+)", lambda m: ("material (all)", m[1])),
        (r"material_random_s\d+", lambda m: ("material (random)", "random")),
        (r"target_remove", lambda m: ("blocking building", "removed")),
        (
            r"target_height_([mp])50",
            lambda m: ("blocking building", f"height {'-' if m[1] == 'm' else '+'}50%"),
        ),
        (r"phantom", lambda m: ("phantom building", "added")),
        (r"baseline_seed(\d+)", lambda m: ("null: solver seed", f"seed {m[1]}")),
    ]
    for pat, f in rules:
        m = re.fullmatch(pat, name)
        if m:
            return f(m)
    return ("other", name)


def conflict_mask(npz, junction_xy, scenarios):
    lanes = npz["lane"]
    edges = np.array([l.rsplit("_", 1)[0] for l in lanes])
    near = (
        np.hypot(npz["x"] - junction_xy[0], npz["y"] - junction_xy[1])
        <= CONFLICT_RADIUS_M
    )
    internal = np.array([l.startswith(":") for l in lanes]) & near
    n = len(lanes)
    mask = np.zeros((n, n), bool)
    for sc in scenarios:
        routes = {
            r.get("id"): set(r.get("edges").split())
            for r in ET.parse(SCEN / sc / "routes.rou.xml").getroot().iter("route")
        }
        a = (np.isin(edges, list(routes["cross_a"])) & near) | internal
        b = (np.isin(edges, list(routes["cross_b"])) & near) | internal
        mask |= a[:, None] & b[None, :]
        mask |= b[:, None] & a[None, :]
    np.fill_diagonal(mask, False)
    return mask


def stats(d, base, var):
    lost = (base >= SENS_DBM) & (var < SENS_DBM)
    gained = (base < SENS_DBM) & (var >= SENS_DBM)
    return {
        "n_links": int(d.size),
        "median_db": float(np.median(d)),
        "p5_db": float(np.percentile(d, 5)),
        "p95_db": float(np.percentile(d, 95)),
        "mean_db": float(d.mean()),
        "frac_abs_gt_1db": float(np.mean(np.abs(d) > 1)),
        "frac_abs_gt_3db": float(np.mean(np.abs(d) > 3)),
        "frac_delivery_lost": float(lost.mean()),
        "frac_delivery_gained": float(gained.mean()),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("junction_dir", type=Path)
    ap.add_argument("--scenarios", nargs="*")
    ap.add_argument("--cm", default="cm", help="channel-map folder under the junction")
    ap.add_argument(
        "--radius",
        type=float,
        default=250.0,
        help="only links between samples within this box half-size of the junction (common area for all junctions)",
    )
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()
    out = a.out or (
        a.junction_dir / ("analysis" if a.cm == "cm" else f"analysis_{a.cm}")
    )
    out.mkdir(parents=True, exist_ok=True)
    plan = json.load(open(a.junction_dir / "plan.json"))
    scenarios = a.scenarios or plan["scenarios"]
    cmdir = a.junction_dir / a.cm
    base = np.load(cmdir / "baseline.npz")
    x, y = base["x"], base["y"]
    inside = (np.abs(x - plan["junction"][0]) <= a.radius) & (
        np.abs(y - plan["junction"][1]) <= a.radius
    )
    in_range = (
        (np.hypot(x[:, None] - x[None, :], y[:, None] - y[None, :]) <= 250.0)
        & inside[:, None]
        & inside[None, :]
    )
    np.fill_diagonal(in_range, False)
    sets = {
        "all": in_range,
        "conflict": conflict_mask(base, plan["junction"], scenarios) & in_range,
    }
    rss0 = np.maximum(TX_DBM + base["gains"], FLOOR_DBM)

    per_variant, pooled = [], {}
    extra = [{"name": p.stem} for p in sorted(cmdir.glob("baseline_seed*.npz"))]
    for v in extra + plan["variants"]:
        f = cmdir / f"{v['name']}.npz"
        if not f.exists():
            continue
        d = np.load(f)
        if not (np.allclose(d["x"], x) and np.allclose(d["y"], y)):
            raise SystemExit(f"{v['name']}: lane samples differ from baseline")
        rss = np.maximum(TX_DBM + d["gains"], FLOOR_DBM)
        g = group_of(v["name"])
        for set_name, m in sets.items():
            delta = (rss - rss0)[m]
            row = {
                "variant": v["name"],
                "type": g[0],
                "level": g[1],
                "link_set": set_name,
                **stats(delta, rss0[m], rss[m]),
            }
            per_variant.append(row)
            pooled.setdefault((g[0], g[1], set_name), []).append(
                (delta, rss0[m], rss[m], row)
            )

    with open(out / "per_variant.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(per_variant[0].keys()))
        w.writeheader()
        w.writerows(per_variant)
    rows = []
    for (t, lvl, set_name), items in pooled.items():
        d = np.concatenate([i[0] for i in items])
        b = np.concatenate([i[1] for i in items])
        r = np.concatenate([i[2] for i in items])
        st = stats(d, b, r)
        seeds = [i[3] for i in items]
        rows.append(
            {
                "type": t,
                "level": lvl,
                "link_set": set_name,
                "variants": len(items),
                **st,
                "seed_range_p5_db": f"{min(s['p5_db'] for s in seeds):.2f}..{max(s['p5_db'] for s in seeds):.2f}",
                "seed_range_p95_db": f"{min(s['p95_db'] for s in seeds):.2f}..{max(s['p95_db'] for s in seeds):.2f}",
            }
        )
    with open(out / "pooled.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    np.savez_compressed(
        out / "deltas.npz",
        **{
            f"{k[0]}|{k[1]}|{k[2]}": np.concatenate([i[0] for i in v])
            for k, v in pooled.items()
        },
    )
    print(
        f"{len(per_variant) // 2} variants; conflict links {int(sets['conflict'].sum())}, all links {int(in_range.sum())}; -> {out}"
    )


if __name__ == "__main__":
    main()
