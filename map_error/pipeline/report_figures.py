# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python report_figures.py <junctions_dir> <sim_dir> <out_dir> [--nlos C07 C09 C10 C12 C15] [--junctions junction_a ...]

Study figures and tables from the per-junction analyses: link-level RSS change by perturbation (pooled over
junctions), simulator deltas (NLOS vs LOS scenarios), main vs diffraction model, and before/after Unity panels.
All figures use local metres or no geography at all.
"""

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ORDER = [
    ("missing buildings", ["10%", "20%", "30%"]),
    ("height bias (all)", ["-50%", "-20%", "+20%", "+50%"]),
    ("height noise (each)", ["+-20%", "+-50%"]),
    ("footprint shift", ["1 m", "2 m", "3 m"]),
    ("footprint scale (all)", ["-10%", "+10%"]),
    ("footprint scale noise", ["+-10%"]),
    ("material (all)", ["concrete", "brick", "glass", "metal", "wood"]),
    ("material (random)", ["random"]),
    ("blocking building", ["removed", "height -50%", "height +50%"]),
    ("phantom building", ["added"]),
    ("null: solver seed", ["seed 43"]),
]


def load_deltas(jdirs, sub="analysis"):
    pooled = {}
    for d in jdirs:
        f = d / sub / "deltas.npz"
        if not f.exists():
            continue
        z = np.load(f)
        for k in z.files:
            t, lvl, s = k.split("|")
            pooled.setdefault((t, lvl, s), []).append(z[k])
    return {k: np.concatenate(v) for k, v in pooled.items()}


def rows_present(deltas, link_set):
    rows = []
    for t, lvls in ORDER:
        for lvl in lvls:
            if (t, lvl, link_set) in deltas:
                rows.append((t, lvl))
    return rows


def link_figure(deltas, out, title_suffix=""):
    rows = rows_present(deltas, "conflict")
    if not rows:
        return []
    table = []
    fig, axs = plt.subplots(
        1,
        2,
        figsize=(13, 0.36 * len(rows) + 1.6),
        sharey=True,
        gridspec_kw={"width_ratios": [2.2, 1]},
        constrained_layout=True,
    )
    y = np.arange(len(rows))[::-1]
    for k, (t, lvl) in enumerate(rows):
        for s, col, off in (("conflict", "#1f77b4", 0.13), ("all", "#999999", -0.13)):
            d = deltas[(t, lvl, s)]
            p5, p25, p50, p75, p95 = np.percentile(d, [5, 25, 50, 75, 95])
            axs[0].plot([p5, p95], [y[k] + off] * 2, color=col, lw=1.2)
            axs[0].plot(
                [p25, p75], [y[k] + off] * 2, color=col, lw=5, solid_capstyle="butt"
            )
            axs[0].plot(p50, y[k] + off, "o", color="white", mec=col, ms=4)
            if s == "conflict":
                gt1 = np.mean(np.abs(d) > 1) * 100
                table.append(
                    {
                        "type": t,
                        "level": lvl,
                        "n_conflict_links": d.size,
                        "median_db": p50,
                        "p5_db": p5,
                        "p95_db": p95,
                        "pct_abs_gt_1db": gt1,
                        "pct_abs_gt_3db": np.mean(np.abs(d) > 3) * 100,
                    }
                )
            axs[1].barh(
                y[k] + off, np.mean(np.abs(d) > 1) * 100, height=0.24, color=col
            )
    axs[0].axvline(0, color="black", lw=0.6)
    axs[0].set_xlabel(
        "RSS change vs baseline per link (dB)\nbar = 5th-95th pct, box = 25th-75th, dot = median"
    )
    axs[1].set_xlabel("links changing by > 1 dB (%)")
    axs[0].set_yticks(y)
    axs[0].set_yticklabels([f"{t}: {lvl}" for t, lvl in rows], fontsize=8)
    axs[0].legend(
        handles=[
            matplotlib.lines.Line2D(
                [], [], color="#1f77b4", lw=4, label="conflict links"
            ),
            matplotlib.lines.Line2D(
                [], [], color="#999999", lw=4, label="all links (<= 250 m)"
            ),
        ],
        loc="lower right",
        fontsize=8,
    )
    fig.suptitle(
        "Per-link received power change under map perturbations" + title_suffix,
        fontsize=11,
    )
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return table


def pooled_tables(jdirs, sub="analysis"):
    agg = {}
    for d in jdirs:
        f = d / sub / "per_variant.csv"
        if not f.exists():
            continue
        for r in csv.DictReader(open(f)):
            agg.setdefault((r["type"], r["level"], r["link_set"]), []).append(r)
    return agg


def junctions_with(jdirs, t, lvl):
    n = 0
    for d in jdirs:
        f = d / "analysis" / "per_variant.csv"
        if f.exists() and any(
            r["type"] == t and r["level"] == lvl for r in csv.DictReader(open(f))
        ):
            n += 1
    return n


def flips_figure(jdirs, out):
    agg = pooled_tables(jdirs)
    rows = [
        (t, lvl) for t, lvls in ORDER for lvl in lvls if (t, lvl, "conflict") in agg
    ]
    if not rows:
        return
    fig, ax = plt.subplots(figsize=(8, 0.33 * len(rows) + 1.4), constrained_layout=True)
    y = np.arange(len(rows))[::-1]
    for k, (t, lvl) in enumerate(rows):
        rs = agg[(t, lvl, "conflict")]
        w = np.array([float(r["n_links"]) for r in rs])
        lost = (
            np.sum(w * np.array([float(r["frac_delivery_lost"]) for r in rs]))
            / w.sum()
            * 100
        )
        gained = (
            np.sum(w * np.array([float(r["frac_delivery_gained"]) for r in rs]))
            / w.sum()
            * 100
        )
        ax.barh(y[k], -lost, color="#d62728", height=0.6)
        ax.barh(y[k], gained, color="#2ca02c", height=0.6)
    ax.axvline(0, color="black", lw=0.6)
    ax.set_yticks(y)
    ax.set_yticklabels([f"{t}: {lvl}" for t, lvl in rows], fontsize=8)
    ax.set_xlabel("conflict links whose delivery flips (%): red = lost, green = gained")
    fig.savefig(out, dpi=150)
    plt.close(fig)


def sim_figure(sim_dirs, out, nlos):
    per = []
    for d in sim_dirs:
        f = d / "sim_paired.csv"
        if f.exists():
            per += list(csv.DictReader(open(f)))
    if not per:
        return []
    groups = [
        (t, lvl)
        for t, lvls in [("free-space map", ["-"])] + ORDER
        for lvl in lvls
        if any(r["type"] == t and r["level"] == lvl for r in per)
    ]
    fig, axs = plt.subplots(
        1,
        2,
        figsize=(14, 0.36 * len(groups) + 1.6),
        sharey=True,
        constrained_layout=True,
    )
    y = np.arange(len(groups))[::-1]
    table = []
    for k, (t, lvl) in enumerate(groups):
        for cls, col, off in (("NLOS", "#d62728", 0.15), ("LOS", "#1f77b4", -0.15)):
            rs = [
                r
                for r in per
                if r["type"] == t
                and r["level"] == lvl
                and ((r["scenario"] in nlos) == (cls == "NLOS"))
            ]
            if not rs:
                continue
            for ax, key in ((axs[0], "d_pair_pdr"), (axs[1], "d_pair_min_distance_m")):
                v = np.array([float(r[key]) for r in rs if r[key] not in ("", "nan")])
                v = v[np.isfinite(v)]
                if not len(v):
                    continue
                ax.plot(np.percentile(v, [5, 95]), [y[k] + off] * 2, color=col, lw=1.2)
                ax.plot(v.mean(), y[k] + off, "o", color=col, ms=4)
            pdr = np.array([float(r["d_pair_pdr"]) for r in rs])
            md = np.array([float(r["d_pair_min_distance_m"]) for r in rs])
            md = md[np.isfinite(md)]
            table.append(
                {
                    "type": t,
                    "level": lvl,
                    "scenarios": cls,
                    "runs": len(rs),
                    "d_pair_pdr_mean": pdr.mean(),
                    "d_pair_pdr_p5": np.percentile(pdr, 5),
                    "d_pair_pdr_p95": np.percentile(pdr, 95),
                    "d_min_dist_mean_m": md.mean() if len(md) else np.nan,
                    "d_min_dist_p5_m": np.percentile(md, 5) if len(md) else np.nan,
                    "d_min_dist_p95_m": np.percentile(md, 95) if len(md) else np.nan,
                    "pct_runs_min_dist_changed": np.mean(np.abs(md) > 1e-6) * 100
                    if len(md)
                    else np.nan,
                }
            )
    for ax in axs:
        ax.axvline(0, color="black", lw=0.6)
    axs[0].set_xlabel(
        "change in conflict-pair BSM delivery (unsafe -> warned vehicle)\ndot = mean, bar = 5th-95th pct over runs"
    )
    axs[1].set_xlabel("change in conflict-pair minimum distance (m)")
    axs[0].set_yticks(y)
    axs[0].set_yticklabels([f"{t}: {lvl}" for t, lvl in groups], fontsize=8)
    axs[0].legend(
        handles=[
            matplotlib.lines.Line2D(
                [], [], color="#d62728", marker="o", label="NLOS scenarios"
            ),
            matplotlib.lines.Line2D(
                [], [], color="#1f77b4", marker="o", label="LOS scenarios"
            ),
        ],
        fontsize=8,
    )
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return table


def physics_figure(jdir, out):
    main = load_deltas([jdir], "analysis")
    rich = load_deltas([jdir], "analysis_cm_rich")
    keys = [
        (t, lvl) for t, lvls in ORDER for lvl in lvls if (t, lvl, "conflict") in rich
    ]
    if not keys:
        return []
    fig, ax = plt.subplots(figsize=(9, 0.45 * len(keys) + 1.4), constrained_layout=True)
    y = np.arange(len(keys))[::-1]
    table = []
    for k, (t, lvl) in enumerate(keys):
        for src, col, off, name in (
            (main, "#1f77b4", 0.15, "tool model"),
            (rich, "#ff7f0e", -0.15, "diffraction model"),
        ):
            if (t, lvl, "conflict") not in src:
                continue
            d = src[(t, lvl, "conflict")]
            p5, p25, p50, p75, p95 = np.percentile(d, [5, 25, 50, 75, 95])
            ax.plot([p5, p95], [y[k] + off] * 2, color=col, lw=1.2)
            ax.plot(
                [p25, p75], [y[k] + off] * 2, color=col, lw=5, solid_capstyle="butt"
            )
            ax.plot(p50, y[k] + off, "o", color="white", mec=col, ms=4)
            table.append(
                {
                    "type": t,
                    "level": lvl,
                    "model": name,
                    "n": d.size,
                    "median_db": p50,
                    "p5_db": p5,
                    "p95_db": p95,
                    "pct_abs_gt_1db": np.mean(np.abs(d) > 1) * 100,
                }
            )
    ax.axvline(0, color="black", lw=0.6)
    ax.set_yticks(y)
    ax.set_yticklabels([f"{t}: {lvl}" for t, lvl in keys], fontsize=8)
    ax.set_xlabel("RSS change vs baseline on conflict links (dB)")
    ax.legend(
        handles=[
            matplotlib.lines.Line2D(
                [],
                [],
                color="#1f77b4",
                lw=4,
                label="tool model (depth 1, no diffraction)",
            ),
            matplotlib.lines.Line2D(
                [],
                [],
                color="#ff7f0e",
                lw=4,
                label="diffraction model (depth 2), +-200 m",
            ),
        ],
        fontsize=8,
        loc="lower right",
    )
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return table


MATERIAL_LEGEND = [
    ("concrete", (199, 199, 194)),
    ("brick", (199, 77, 51)),
    ("glass", (89, 179, 250)),
    ("metal", (77, 82, 107)),
    ("wood", (217, 158, 77)),
]


def unity_panels(jdir, out, view, variants):
    vdir = jdir / "views"
    cells = [("before (baseline)", vdir / f"{view}__before.png")]
    for v, label in variants:
        p = vdir / f"{view}__{v}.png"
        if p.exists():
            cells.append((label, p))
    if len(cells) < 2:
        return
    w, h = 800, 450
    cols = 2
    rows = (len(cells) + 1) // 2
    sheet = Image.new("RGB", (cols * w, rows * (h + 34)), "white")
    draw = ImageDraw.Draw(sheet)
    try:
        font = ImageFont.truetype("arial.ttf", 24)
    except OSError:
        font = ImageFont.load_default()
    for k, (label, p) in enumerate(cells):
        x, yy = (k % cols) * w, (k // cols) * (h + 34)
        sheet.paste(Image.open(p).resize((w, h)), (x, yy + 34))
        draw.text((x + 8, yy + 4), label, fill="black", font=font)
        if "material" in label:
            for i, (name, col) in enumerate(MATERIAL_LEGEND):
                lx, ly = x + 12 + i * 152, yy + 34 + h - 34
                draw.rectangle([lx, ly, lx + 140, ly + 26], fill="white")
                draw.rectangle(
                    [lx + 4, ly + 4, lx + 22, ly + 22], fill=col, outline="black"
                )
                draw.text((lx + 28, ly + 1), name, fill="black", font=font)
    sheet.save(out)


def junction_table(jdirs, sim_dir):

    rows = []
    for d in jdirs:
        sim = sim_dir / f"m3_{d.name}"
        if not (sim / "sim_pooled.csv").exists():
            continue
        plan = json.load(open(d / "plan.json"))
        base = [
            r
            for r in csv.DictReader(open(sim / "link_metrics.csv"))
            if r["variant"] == "baseline"
        ]
        pooled = [
            r
            for r in csv.DictReader(open(sim / "sim_pooled.csv"))
            if r["scenario"] == "all" and r["type"] != "free-space map"
        ]
        free = next(
            (
                r
                for r in csv.DictReader(open(sim / "sim_pooled.csv"))
                if r["scenario"] == "all" and r["type"] == "free-space map"
            ),
            None,
        )
        top = sorted(
            pooled, key=lambda r: -abs(float(r["d_pair_min_distance_m_mean"]))
        )[:3]
        rows.append(
            {
                "junction": d.name,
                "scenarios": " ".join(plan["scenarios"]),
                "blocking_building": "yes" if plan["targets"] else "no",
                "base_pair_pdr": np.mean(
                    [float(r["link.pair_pdr_1to0"]) for r in base]
                ),
                "base_min_dist_m": np.mean(
                    [float(r["pair_min_distance"]) for r in base]
                ),
                "free_space_d_pdr": float(free["d_pair_pdr_mean"]) if free else np.nan,
                "free_space_d_min_dist_m": float(free["d_pair_min_distance_m_mean"])
                if free
                else np.nan,
                "largest_effects_on_min_dist": "; ".join(
                    f"{r['type']} {r['level']}: {float(r['d_pair_min_distance_m_mean']):+.2f} m / pdr {float(r['d_pair_pdr_mean']):+.3f}"
                    for r in top
                    if abs(float(r["d_pair_min_distance_m_mean"])) > 0.05
                )
                or "none > 0.05 m",
            }
        )
    return rows


def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    fmt = lambda v: f"{v:.3g}" if isinstance(v, float) else str(v)
    keys = list(rows[0].keys())
    md = ["| " + " | ".join(keys) + " |", "|" + "---|" * len(keys)]
    md += ["| " + " | ".join(fmt(r[k]) for k in keys) + " |" for r in rows]
    path.with_suffix(".md").write_text(chr(10).join(md) + chr(10))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("junctions_dir", type=Path)
    ap.add_argument("sim_dir", type=Path)
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("--nlos", nargs="*", default=["C07", "C09", "C10", "C12", "C15"])
    ap.add_argument(
        "--junctions", nargs="*", help="only these junction folders (default: all)"
    )
    a = ap.parse_args()
    a.out_dir.mkdir(parents=True, exist_ok=True)
    jdirs = sorted(
        p
        for p in a.junctions_dir.glob("junction_*")
        if p.is_dir() and (not a.junctions or p.name in a.junctions)
    )
    deltas = load_deltas(jdirs)
    n_with = sum((d / "analysis" / "deltas.npz").exists() for d in jdirs)
    link_rows = link_figure(
        deltas, a.out_dir / "fig_link_delta.png", f" ({n_with} junctions)"
    )
    agg = pooled_tables(jdirs)
    for r in link_rows:
        rs = agg.get((r["type"], r["level"], "conflict"), [])
        w = np.array([float(x["n_links"]) for x in rs])
        for key, col in (
            ("pct_delivery_lost", "frac_delivery_lost"),
            ("pct_delivery_gained", "frac_delivery_gained"),
        ):
            r[key] = (
                float(np.sum(w * np.array([float(x[col]) for x in rs])) / w.sum() * 100)
                if len(rs)
                else np.nan
            )
        r["junctions"] = junctions_with(jdirs, r["type"], r["level"])
    write_csv(a.out_dir / "table_link_delta.csv", link_rows)
    flips_figure(jdirs, a.out_dir / "fig_delivery_flips.png")
    sims = [a.sim_dir / f"m3_{d.name}" for d in jdirs]
    write_csv(
        a.out_dir / "table_sim_delta.csv",
        sim_figure(sims, a.out_dir / "fig_sim_delta.png", a.nlos),
    )
    write_csv(a.out_dir / "table_junctions.csv", junction_table(jdirs, a.sim_dir))
    ja = a.junctions_dir / "junction_a"
    write_csv(
        a.out_dir / "table_physics.csv",
        physics_figure(ja, a.out_dir / "fig_physics_sensitivity.png"),
    )
    for jd in jdirs:
        poses = (
            json.load(open(jd / "views" / "poses.json"))
            if (jd / "views" / "poses.json").exists()
            else []
        )
        view = next((p["name"] for p in poses), f"{jd.name}_overview")
        unity_panels(
            jd,
            a.out_dir / f"unity_{jd.name}.png",
            view,
            [
                ("target_remove", "blocking building removed (ghost)"),
                ("target_height_p50", "blocking building +50% height"),
                ("target_height_m50", "blocking building -50% height"),
                ("shift_3m_s1", "all footprints shifted 3 m"),
                ("remove_30_s1", "30% of buildings removed (ghosts)"),
                ("materials_before", "unperturbed ITU materials"),
                ("material_random_s1", "random ITU materials"),
            ],
        )
        unity_panels(
            jd,
            a.out_dir / f"unity_{jd.name}_phantom.png",
            "phantom_frame",
            [("phantom", "phantom building added")],
        )
    print("figures ->", a.out_dir)


if __name__ == "__main__":
    main()
