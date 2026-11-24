# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""
fig5.py

Overview

	Draws the map error figure of the paper (Fig. 5, map-error.pdf) from the
	map error study package: for each error type, the share of conflict links
	that lose or gain reception, and the change in the conflict pair's PDR and
	minimum separation, against the original map under the same seeds.
	Scenarios are split by whether a building blocks the line of sight between
	the two vehicles on the original map.

Usage

	python map_error/fig5.py STUDY OUT

		STUDY   the study package folder (map_error_study/, holding all_junctions/ and junctions/)
		OUT     output folder, created as given

	Takes about 10 s.

Outputs (in OUT)

	map-error.pdf   the figure, 3.33 x 2.05 in
	map-error.png   the same at 300 dpi
	map-error.csv   every plotted number, one line per row and scenario group

Definitions

	Rows: the most harmful tested level of each error type. Heights pool
	every tested height variant.

	Links lost / gained, from the channel maps (STUDY/junctions/*/data/channel_maps):
	a conflict link goes from a sample within 6 m of the unsafe vehicle's
	approach to a sample within 6 m of the warned vehicle's approach. An
	approach is the vehicle's original map trajectory (all seeds) within
	150 m of the junction centre, up to its closest point to the centre.
	RSS = 22 dBm + gain, floored at -120 dBm; a link is up at -90 dBm or
	more. Lost: up on the original map, down after the error; gained the
	reverse. Percentages pool every link of every variant of the row.

	PDR and separation, from the paired simulator runs
	(STUDY/all_junctions/data/simulator_sim_paired.csv): marker = mean
	change over runs, bar = 5th to 95th percentile.

Requirements

	Python with numpy and matplotlib.
"""

import argparse
import csv
import re
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

TX_DBM = 22.0
FLOOR_DBM = -120.0
UP_DBM = -90.0
APPROACH_M = 150.0
SNAP_M = 6.0
BLOCKED = {"C07", "C09", "C10", "C12", "C15"}

ROWS = [
    (
        "Height ±20–50%",
        r"height_bias|height_noise|target_height",
        lambda t, lv: t in ("height bias (all)", "height noise (each)")
        or (t == "blocking building" and lv.startswith("height")),
    ),
    (
        "Material: all glass",
        r"material_all_glass$",
        lambda t, lv: t == "material (all)" and lv == "glass",
    ),
    (
        "Footprints moved 3 m",
        r"shift_3m",
        lambda t, lv: t == "footprint shift" and lv == "3 m",
    ),
    (
        "30% of bldgs. missing",
        r"remove_30",
        lambda t, lv: t == "missing buildings" and lv == "30%",
    ),
    (
        "Blocking bldg. missing",
        r"target_remove$",
        lambda t, lv: t == "blocking building" and lv == "removed",
    ),
    ("Extra bldg. added", r"phantom$", lambda t, lv: t == "phantom building"),
]
GROUPS = ("blocked", "clear")


def rss(npz):
    r = TX_DBM + np.load(npz)["gains"]
    r[~np.isfinite(r)] = FLOOR_DBM
    return np.maximum(r, FLOOR_DBM)


def approaches(path, cx, cy, scenarios):

    with open(path, encoding="utf-8") as f:
        head = f.readline().rstrip("\n").split(",")
        cols = [
            head.index(c)
            for c in (
                "scenario",
                "variant",
                "seed",
                "time",
                "vehicle_id",
                "sim_x",
                "sim_y",
            )
        ]
        raw = {}
        for line in f:
            p = line.split(",", max(cols) + 1)
            sc, var, seed, t, vid, x, y = (p[c] for c in cols)
            if var == "baseline" and sc in scenarios:
                raw.setdefault((sc, int(vid)), []).append(
                    (float(seed), float(t), float(x), float(y))
                )
    out = {}
    for key, rows in raw.items():
        a = np.array(rows)
        keep = []
        for s in np.unique(a[:, 0]):
            q = a[a[:, 0] == s]
            q = q[np.argsort(q[:, 1], kind="stable")]
            r = np.hypot(q[:, 2] - cx, q[:, 3] - cy)
            keep.append(q[(q[:, 1] <= q[np.argmin(r), 1]) & (r <= APPROACH_M), 2:])
        out[key] = np.concatenate(keep)
    return out


def links(study):

    acc = {(i, g): np.zeros(3, int) for i in range(len(ROWS)) for g in GROUPS}
    with open(study / "all_junctions/data/junctions.csv", encoding="utf-8") as f:
        junctions = list(csv.DictReader(f))
    for j in junctions:
        d = study / "junctions" / j["junction"] / "data"
        cx, cy, scenarios = float(j["x"]), float(j["y"]), j["scenarios"].split()
        base = np.load(d / "channel_maps/baseline.npz")
        sx, sy = base["x"], base["y"]
        app = approaches(d / "simulator_m3/pair_trajectories.csv", cx, cy, scenarios)
        pairs = {}
        for sc in scenarios:
            near = {}
            for vid in (0, 1):
                p = app[sc, vid]
                dmin = np.min(
                    np.hypot(sx[:, None] - p[None, :, 0], sy[:, None] - p[None, :, 1]),
                    axis=1,
                )
                near[vid] = np.nonzero(dmin <= SNAP_M)[0]
            T, R = (m.ravel() for m in np.meshgrid(near[1], near[0], indexing="ij"))
            pairs[sc] = (T[T != R], R[T != R])
        rb = rss(d / "channel_maps/baseline.npz")
        for npz in sorted((d / "channel_maps").glob("*.npz")):
            row = next(
                (i for i, r in enumerate(ROWS) if re.match(r[1], npz.stem)), None
            )
            if row is None:
                continue
            rv = rss(npz)
            for sc, (T, R) in pairs.items():
                b, x = rb[T, R], rv[T, R]
                acc[row, "blocked" if sc in BLOCKED else "clear"] += [
                    len(T),
                    ((b >= UP_DBM) & (x < UP_DBM)).sum(),
                    ((b < UP_DBM) & (x >= UP_DBM)).sum(),
                ]
        print(j["junction"], flush=True)
    return acc


def runs(study):

    acc = {(i, g): ([], []) for i in range(len(ROWS)) for g in GROUPS}
    with open(
        study / "all_junctions/data/simulator_sim_paired.csv", encoding="utf-8"
    ) as f:
        for r in csv.DictReader(f):
            for i, row in enumerate(ROWS):
                if row[2](r["type"], r["level"]):
                    pdr, sep = acc[
                        i, "blocked" if r["scenario"] in BLOCKED else "clear"
                    ]
                    pdr.append(float(r["d_pair_pdr"]))
                    sep.append(float(r["d_pair_min_distance_m"]))
    return {k: tuple(np.array(v) for v in vs) for k, vs in acc.items()}


def table(study):
    lk, rn = links(study), runs(study)
    out = []
    for i, row in enumerate(ROWS):
        for g in GROUPS:
            n, lost, gained = lk[i, g]
            pdr, sep = rn[i, g]
            out.append(
                dict(
                    row=row[0],
                    group=g,
                    links=n,
                    lost_pct=100 * lost / n,
                    gained_pct=100 * gained / n,
                    runs=len(pdr),
                    pdr_mean=np.nanmean(pdr),
                    pdr_p5=np.nanquantile(pdr, 0.05),
                    pdr_p95=np.nanquantile(pdr, 0.95),
                    sep_mean_m=np.nanmean(sep),
                    sep_p5_m=np.nanquantile(sep, 0.05),
                    sep_p95_m=np.nanquantile(sep, 0.95),
                )
            )
    return out


GRAY, GRID = "#262626", "#DEDEDE"
COLOR = {"blocked": "#0072BD", "clear": "#D95319"}
MARKER = {"blocked": "o", "clear": "s"}
OFFSET = {"blocked": 0.17, "clear": -0.17}
TICK, LEGEND = 7.5, 7.0
AXLW, DATALW, MS, CAP, BARH = 0.25, 0.75, 3.0, 2.5, 0.30


def plot(tab, out):
    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": ["Times", "Times New Roman", "Nimbus Roman", "DejaVu Serif"],
            "font.size": TICK,
            "pdf.fonttype": 42,
            "axes.unicode_minus": False,
            "axes.linewidth": AXLW,
            "axes.edgecolor": GRAY,
            "axes.labelcolor": GRAY,
            "axes.labelsize": TICK * 1.1,
            "xtick.color": GRAY,
            "ytick.color": GRAY,
            "xtick.labelsize": TICK,
            "ytick.labelsize": TICK,
            "xtick.major.pad": 2.0,
            "ytick.major.pad": 3.0,
        }
    )
    W, H = 3.33, 2.05
    left, right, bottom, top, gap = 0.318, 0.990, 0.215, 0.865, 0.022
    pw = (right - left - 2 * gap) / 3
    fig = plt.figure(figsize=(W, H))
    axes = [
        fig.add_axes([left + i * (pw + gap), bottom, pw, top - bottom])
        for i in range(3)
    ]
    ys = list(range(len(ROWS)))[::-1]
    at = {(r["row"], r["group"]): r for r in tab}

    for ax in axes:
        ax.set_ylim(-0.6, len(ROWS) - 0.4)
        ax.set_yticks(ys)
        ax.set_axisbelow(True)
        ax.grid(axis="x", color=GRID, linewidth=AXLW)
        ax.tick_params(
            axis="x", direction="in", length=3.0, width=AXLW, color=GRAY, top=True
        )
        ax.tick_params(axis="y", length=0)
        ax.axvline(0, color=GRAY, linewidth=AXLW, zorder=1.5)
        for s in ax.spines.values():
            s.set_linewidth(AXLW)
            s.set_color(GRAY)

    ax = axes[0]
    for row, y in zip(ROWS, ys):
        for g in GROUPS:
            r = at[row[0], g]
            for x0, w in ((-r["lost_pct"], r["lost_pct"]), (0.0, r["gained_pct"])):
                if w > 0:
                    ax.add_patch(
                        Rectangle(
                            (x0, y + OFFSET[g] - BARH / 2),
                            w,
                            BARH,
                            facecolor=COLOR[g],
                            edgecolor="black",
                            linewidth=0.3,
                        )
                    )
    ax.set_xlim(-17, 17)
    ax.set_xticks([-10, 0, 10])
    ax.set_xlabel("Links lost (-) /\ngained (+) (%)", linespacing=1.0)

    for ax, key, xlim, xt, label in (
        (axes[1], "pdr", (-0.17, 0.17), [-0.1, 0, 0.1], "PDR change"),
        (axes[2], "sep", (-5.2, 7.6), [-4, 0, 4], "Separation\nchange (m)"),
    ):
        unit = "_m" if key == "sep" else ""
        for row, y in zip(ROWS, ys):
            for g in GROUPS:
                r = at[row[0], g]
                lo, hi = r[f"{key}_p5{unit}"], r[f"{key}_p95{unit}"]
                ax.errorbar(
                    (lo + hi) / 2,
                    y + OFFSET[g],
                    xerr=(hi - lo) / 2,
                    fmt="none",
                    ecolor=COLOR[g],
                    elinewidth=DATALW,
                    capsize=CAP / 2,
                    capthick=DATALW,
                    zorder=3,
                )
                ax.plot(
                    r[f"{key}_mean{unit}"],
                    y + OFFSET[g],
                    marker=MARKER[g],
                    color=COLOR[g],
                    markersize=MS,
                    markeredgewidth=0.4,
                    linestyle="none",
                    zorder=4,
                )
        ax.set_xlim(*xlim)
        ax.set_xticks(xt)
        ax.set_xticklabels([f"{v:g}" for v in xt])
        ax.set_xlabel(label, linespacing=1.0)

    axes[0].set_yticklabels([r[0] for r in ROWS])
    for ax in axes[1:]:
        ax.tick_params(axis="y", labelleft=False)
    for ax in axes:
        ax.xaxis.labelpad = 1.5

    handles = [
        Line2D(
            [],
            [],
            color=COLOR[g],
            marker=MARKER[g],
            markersize=MS,
            linewidth=DATALW,
            markeredgewidth=0.4,
        )
        for g in GROUPS
    ]
    leg = fig.legend(
        handles,
        ["LoS blocked on original map", "LoS clear on original map"],
        loc="lower right",
        bbox_to_anchor=(right, top + 0.012),
        ncol=2,
        fancybox=False,
        fontsize=LEGEND,
        handlelength=1.5,
        handletextpad=0.35,
        columnspacing=1.0,
        borderpad=0.3,
        borderaxespad=0.0,
    )
    fr = leg.get_frame()
    fr.set_edgecolor(GRAY)
    fr.set_linewidth(AXLW)
    fr.set_alpha(1)
    inv = fig.transFigure.inverted()
    for _ in range(3):
        fig.canvas.draw()
        dx = (
            axes[2].get_window_extent().transformed(inv).x1
            - leg.get_window_extent().transformed(inv).x1
        )
        x = leg.get_bbox_to_anchor().transformed(inv).x1
        leg.set_bbox_to_anchor((x + dx, top + 0.012), transform=fig.transFigure)

    fig.savefig(out / "map-error.pdf")
    fig.savefig(out / "map-error.png", dpi=300)


def main():
    ap = argparse.ArgumentParser(
        description="Draws the map error figure (Fig. 5) from the study package."
    )
    ap.add_argument("study", type=Path)
    ap.add_argument("out", type=Path)
    a = ap.parse_args()
    tab = table(a.study)
    a.out.mkdir(parents=True, exist_ok=True)
    with open(a.out / "map-error.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(tab[0]))
        w.writeheader()
        w.writerows(
            {k: f"{v:.6g}" if isinstance(v, float) else v for k, v in r.items()}
            for r in tab
        )
    plot(tab, a.out)
    print("wrote", a.out / "map-error.pdf")


if __name__ == "__main__":
    main()
