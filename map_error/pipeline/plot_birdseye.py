# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python plot_birdseye.py <unity_site.json> <osm.net.xml.gz> <scenario_manifest.csv> <out.png>"""

import csv
import gzip
import json
import sys
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection, PolyCollection
from pyproj import Proj
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union
from shapely.strtree import STRtree


def load_net(path):
    root = ET.parse(gzip.open(path)).getroot()
    loc = root.find("location")
    offset = tuple(map(float, loc.get("netOffset").split(",")))
    bounds = tuple(map(float, loc.get("convBoundary").split(",")))
    lanes = []
    for e in root.iter("edge"):
        if e.get("function") == "internal":
            continue
        for ln in e.iter("lane"):
            lanes.append(
                np.array(
                    [tuple(map(float, p.split(","))) for p in ln.get("shape").split()]
                )
            )
    junctions = {
        j.get("id"): (float(j.get("x")), float(j.get("y")))
        for j in root.iter("junction")
    }
    return loc.get("projParameter"), offset, bounds, lanes, junctions


def unity_to_sumo(frame, proj, offset, x, z, rotate=True):
    lat = frame["latitude"] + z / frame["meters_per_deg_lat"]
    lon = frame["longitude"] + x / frame["meters_per_deg_lon"]
    if not rotate:
        cx, cy = proj(frame["longitude"], frame["latitude"])
        return cx + x + offset[0], cy + z + offset[1]
    ux, uy = proj(lon, lat)
    return ux + offset[0], uy + offset[1]


def footprints(site, proj, offset, rotate=True):
    out = []
    for b in site["buildings"]:
        v = np.array(b["v"]).reshape(-1, 3)
        t = np.array(b["t"]).reshape(-1, 3)
        top = v[:, 1].max()
        roof = [tri for tri in t if np.all(v[tri, 1] > top - 1e-3)]
        if not roof:
            continue
        sx, sy = unity_to_sumo(site["frame"], proj, offset, v[:, 0], v[:, 2], rotate)
        poly = unary_union(
            [
                Polygon(np.c_[sx[tri], sy[tri]])
                for tri in roof
                if Polygon(np.c_[sx[tri], sy[tri]]).area > 0
            ]
        )
        out.append((poly, top, v[:, 0].mean(), v[:, 2].mean(), b["id"]))
    return out


def ground_at(site, x, z):
    g = site["ground"]
    n, o, s = g["n"], g["origin"], g["step"]
    c = int(round((x - o) / s))
    r = int(round((z - o) / s))
    y = g["y"][min(max(r, 0), n - 1) * n + min(max(c, 0), n - 1)]
    return 0.0 if y is None else y


def road_points_inside(fps, lanes, step=2.0):
    tree = STRtree([f[0] for f in fps])
    total = inside = 0
    for lane in lanes:
        for a, b in zip(lane[:-1], lane[1:]):
            n = max(1, int(np.hypot(*(b - a)) / step))
            for k in range(n):
                p = Point(a + (b - a) * k / n)
                total += 1
                inside += any(tree.geometries[i].contains(p) for i in tree.query(p))
    return inside, total


def main(site_path, net_path, manifest_path, out_png):
    site = json.load(open(site_path))
    proj_str, offset, bounds, lanes, junctions = load_net(net_path)
    proj = Proj(proj_str)

    fps = footprints(site, proj, offset)
    heights = np.array([top - ground_at(site, cx, cz) for _, top, cx, cz, _ in fps])
    scen = sorted({r["junction"] for r in csv.DictReader(open(manifest_path))})

    inside, total = road_points_inside(fps, lanes)
    naive_inside, _ = road_points_inside(
        footprints(site, proj, offset, rotate=False), lanes
    )
    print(
        f"buildings={len(fps)} height median={np.median(heights):.1f} m range=[{heights.min():.1f},{heights.max():.1f}]"
    )
    print(
        f"road samples inside buildings: {inside}/{total} ({100 * inside / total:.2f}%) "
        f"vs {naive_inside} ({100 * naive_inside / total:.2f}%) without UTM convergence"
    )

    fig, ax = plt.subplots(figsize=(12, 8.6))
    ax.add_collection(LineCollection(lanes, colors="#b0b0b0", linewidths=0.4, zorder=1))
    polys, cols = [], []
    norm = plt.Normalize(0, np.percentile(heights, 98))
    cmap = plt.get_cmap("Greys")
    for (poly, *_), h in zip(fps, heights):
        for p in getattr(poly, "geoms", [poly]):
            polys.append(np.asarray(p.exterior.coords))
            cols.append(cmap(0.35 + 0.6 * norm(h)))
    ax.add_collection(
        PolyCollection(
            polys, facecolors=cols, edgecolors="#202020", linewidths=0.2, zorder=2
        )
    )
    jx, jy = zip(*(junctions[j] for j in scen))
    ax.scatter(
        jx, jy, s=70, facecolors="none", edgecolors="#d62728", linewidths=1.2, zorder=3
    )
    x0, y0, x1, y1 = bounds
    ax.plot(
        [x0, x1, x1, x0, x0],
        [y0, y0, y1, y1, y0],
        ls="--",
        lw=0.6,
        color="#606060",
        zorder=0,
    )
    ax.set_xlim(x0 - 50, x1 + 50)
    ax.set_ylim(y0 - 50, y1 + 50)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    sm = plt.cm.ScalarMappable(
        norm=norm,
        cmap=plt.matplotlib.colors.ListedColormap(cmap(np.linspace(0.35, 0.95, 256))),
    )
    fig.colorbar(sm, ax=ax, fraction=0.025, pad=0.01, label="building height (m)")
    fig.tight_layout()
    fig.savefig(out_png, dpi=200)
    print(f"wrote {out_png}")


if __name__ == "__main__":
    main(*sys.argv[1:5])
