# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python radio_figures.py <junction_dir> <edge_id> <dist_before_junction_m> <variant> [<variant> ...] [--half 200]

Before / after / difference radio maps (RSS at 1.5 m above ground, exact per-receiver solves on a 5 m grid)
for a transmitter on the given SUMO edge, a given distance before the junction, for each perturbed variant.
Figures and the grids go to <junction_dir>/radiomaps/.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import channel_map as cm
from analyze import group_of
import rt_selfcheck as rc

import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from shapely.geometry import LineString, Point

NET = Path(__file__).resolve().parents[2] / "scenarios/sumo/rit/osm.net.xml.gz"


def tx_point(junction_xy, edge_id, back_m):
    shapes = __import__("pick_targets").edge_shapes(NET)
    line = LineString(shapes[edge_id])
    s = line.project(Point(junction_xy))
    p = line.interpolate(max(0.0, s - back_m))
    return np.array([p.x, p.y])


def grid_for(scene_dir, txy, half, cache):
    if cache.exists():
        d = np.load(cache)
        return d["X"], d["Y"], d["rss"], d["cls"], d["txp"]
    args = cm.build_parser().parse_args(
        ["--scene-dir", str(scene_dir), "--net", str(NET), "--output", "unused.csv"]
    )
    X, Y, rss, cls, txp = rc.grid_radio_map(args, scene_dir, txy, half=half)
    np.savez_compressed(cache, X=X, Y=Y, rss=rss, cls=cls, txp=txp)
    return X, Y, rss, cls, txp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("junction_dir", type=Path)
    ap.add_argument("edge")
    ap.add_argument("back_m", type=float)
    ap.add_argument("variants", nargs="+")
    ap.add_argument("--half", type=float, default=200.0)
    a = ap.parse_args()
    out = a.junction_dir / "radiomaps"
    out.mkdir(exist_ok=True)
    meta = json.load(open(a.junction_dir / "scene_baseline" / "scene_meta.json"))
    plan = json.load(open(a.junction_dir / "plan.json"))
    txy = tx_point(plan["junction"], a.edge, a.back_m) - np.array(
        [meta["origin_x"], meta["origin_y"]]
    )
    base_dir = a.junction_dir / "scene_baseline"
    Xb, Yb, rb, cb, txp = grid_for(base_dir, txy, a.half, out / "grid_baseline.npz")
    roofs_b = rc.roof_polys(base_dir)
    for v in a.variants:
        vdir = a.junction_dir / "scenes" / v
        X, Y, rv, cv, _ = grid_for(vdir, txy, a.half, out / f"grid_{v}.npz")
        roofs_v = rc.roof_polys(vdir)
        fb = np.where(np.isfinite(rb), rb, -120.0)
        fv = np.where(np.isfinite(rv), rv, -120.0)
        outside = (cb > 0) & (cv > 0)
        diff = np.where(outside, np.maximum(fv, -120) - np.maximum(fb, -120), np.nan)
        fig, axs = plt.subplots(1, 3, figsize=(18, 5.6), constrained_layout=True)
        label = "{}: {}".format(*group_of(v))
        for ax, data, cls, roofs, title in (
            (axs[0], rb, cb, roofs_b, "unperturbed scene"),
            (axs[1], rv, cv, roofs_v, label),
        ):
            im = ax.pcolormesh(
                X,
                Y,
                np.where(cls == 0, np.nan, np.where(np.isfinite(data), data, -121)),
                cmap="viridis",
                vmin=-110,
                vmax=-40,
                shading="nearest",
            )
            ax.add_collection(
                PolyCollection(
                    roofs, facecolors="#bbbbbb", edgecolors="black", linewidths=0.3
                )
            )
            ax.set_title(title, fontsize=11)
        fig.colorbar(
            im, ax=axs[:2], label="RSS at 1.5 m above ground (dBm)", shrink=0.9
        )
        im2 = axs[2].pcolormesh(
            X, Y, diff, cmap="RdBu_r", vmin=-30, vmax=30, shading="nearest"
        )
        axs[2].add_collection(
            PolyCollection(
                roofs_b,
                facecolors="none",
                edgecolors="#cc0000",
                linewidths=0.6,
                linestyles="--",
            )
        )
        axs[2].add_collection(
            PolyCollection(
                roofs_v, facecolors="#bbbbbb", edgecolors="black", linewidths=0.3
            )
        )
        axs[2].set_title(
            "difference (perturbed - unperturbed)"
            + chr(10)
            + "dashed = original footprints",
            fontsize=10,
        )
        fig.colorbar(im2, ax=axs[2], label="RSS change (dB)", shrink=0.9)
        for ax in axs:
            ax.plot(*txp[:2], marker="*", color="red", ms=13, mec="black")
            ax.set_xlim(X.min(), X.max())
            ax.set_ylim(Y.min(), Y.max())
            ax.set_aspect("equal")
            ax.set_xlabel("x (m)")
            ax.set_ylabel("y (m)")
        fig.savefig(out / f"radiomap_{v}.png", dpi=130)
        plt.close(fig)
        changed = np.isfinite(diff) & (np.abs(diff) > 1)
        print(
            f"{v}: receivers {int(np.isfinite(diff).sum())}, |change| > 1 dB at {changed.mean() * 100:.1f}% of grid "
            f"(p5 {np.nanpercentile(diff, 5):.1f}, p95 {np.nanpercentile(diff, 95):.1f} dB)",
            flush=True,
        )


if __name__ == "__main__":
    main()
