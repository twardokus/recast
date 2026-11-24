# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python pick_targets.py <unity_site.json> <osm.net.xml.gz> <scenario_manifest.csv> <scenarios_dir> <out.json>

For each mined scenario, sample both conflict approaches 5-100 m before the junction and find the
Unity-generated building that blocks the most approach-to-approach sightlines.
"""

import collections
import csv
import gzip
import json
import sys
import xml.etree.ElementTree as ET

import numpy as np
from pyproj import Proj
from shapely.geometry import LineString, Point
from shapely.strtree import STRtree

from plot_birdseye import footprints, load_net

APPROACH_DISTANCES = np.arange(5.0, 101.0, 5.0)


def edge_shapes(net_path):
    root = ET.parse(gzip.open(net_path)).getroot()
    shapes = {}
    for e in root.iter("edge"):
        if e.get("function") == "internal":
            continue
        lane = e.find("lane")
        shapes[e.get("id")] = [
            tuple(map(float, p.split(","))) for p in lane.get("shape").split()
        ]
    return shapes


def approach_points(route_pts, junction):
    line = LineString(route_pts)
    s_j = line.project(Point(junction))
    return [line.interpolate(s_j - d) for d in APPROACH_DISTANCES if s_j - d >= 0]


def main(site_path, net_path, manifest_path, scen_dir, out_path):
    site = json.load(open(site_path))
    proj_str, offset, _, _, junctions = load_net(net_path)
    fps = footprints(site, Proj(proj_str), offset)
    polys = [f[0] for f in fps]
    ids = [f[4] for f in fps]
    tree = STRtree(polys)
    shapes = edge_shapes(net_path)

    out = []
    for row in csv.DictReader(open(manifest_path)):
        routes = {
            r.get("id"): r.get("edges").split()
            for r in ET.parse(f"{scen_dir}/{row['scenario']}/routes.rou.xml")
            .getroot()
            .iter("route")
        }
        jxy = junctions[row["junction"]]
        pa = approach_points([p for e in routes["cross_a"] for p in shapes[e]], jxy)
        pb = approach_points([p for e in routes["cross_b"] for p in shapes[e]], jxy)
        counts = collections.Counter()
        blocked = 0
        for a in pa:
            for b in pb:
                hit = [
                    i
                    for i in tree.query(LineString([a, b]))
                    if polys[i].intersects(LineString([a, b]))
                ]
                blocked += bool(hit)
                counts.update(hit)
        total = len(pa) * len(pb)
        best = counts.most_common(1)
        rec = {
            "scenario": row["scenario"],
            "junction": row["junction"],
            "junction_xy": jxy,
            "pairs": total,
            "nlos_fraction": round(blocked / total, 3) if total else None,
            "target_building": int(ids[best[0][0]]) if best else None,
            "target_blocks_fraction": round(best[0][1] / total, 3) if best else 0.0,
            "target_centroid_xy": list(polys[best[0][0]].centroid.coords[0])
            if best
            else None,
        }
        out.append(rec)
        print(rec)
    json.dump(out, open(out_path, "w"), indent=1)


if __name__ == "__main__":
    main(*sys.argv[1:6])
