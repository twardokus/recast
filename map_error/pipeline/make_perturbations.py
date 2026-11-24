# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python make_perturbations.py <junction_dir> <x> <y> [--target ID ...] [--scenarios C10 C12 ...] [--seeds 5] [--out FILE]

Writes <junction_dir>/plan.json (or --out): the study's map-error variants of the buildings generated in
<junction_dir> (unity_scene.py output), drawn here and written as explicit per-building ErrorGenerator.cs operations
(Unity frame, metres, x east, z north). Run them with unity_scene.py --plan.
"""

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import numpy as np
from pyproj import Proj
from shapely.geometry import LineString, Polygon
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
NET = REPO / "scenarios/sumo/rit/osm.net.xml.gz"
SCEN = REPO / "scenarios/mined/rit"
sys.path.insert(0, str(HERE))
from pick_targets import approach_points, edge_shapes
from plot_birdseye import footprints, load_net

MATERIALS = ["concrete", "brick", "glass", "metal", "wood"]


def rng_for(name):
    return np.random.default_rng(zlib.crc32(name.encode()))


def phantom_box(site, proj, offset, jx, jy, scenarios, existing):

    root = ET.parse(__import__("gzip").open(NET)).getroot()
    lanes = []
    for e in root.iter("edge"):
        if e.get("function") in ("walkingarea", "crossing"):
            continue
        for ln in e.iter("lane"):
            pts = [tuple(map(float, p.split(","))) for p in ln.get("shape").split()]
            if len(pts) >= 2 and min(math.hypot(x - jx, y - jy) for x, y in pts) < 150:
                lanes.append(
                    LineString(pts).buffer(float(ln.get("width", 3.2)) / 2 + 3.0)
                )
    road = unary_union(lanes)
    shapes = edge_shapes(NET)
    pairs = []
    for sc in scenarios:
        routes = {
            r.get("id"): r.get("edges").split()
            for r in ET.parse(SCEN / sc / "routes.rou.xml").getroot().iter("route")
        }
        pa = approach_points(
            [p for e in routes["cross_a"] for p in shapes[e]], (jx, jy)
        )
        pb = approach_points(
            [p for e in routes["cross_b"] for p in shapes[e]], (jx, jy)
        )
        pairs += [LineString([a, b]) for a in pa for b in pb]
    best = None
    for r in np.arange(14.0, 46.0, 2.0):
        for ang in np.arange(0.0, 360.0, 7.5):
            cx, cy = jx + r * math.cos(math.radians(ang)), jy + r * math.sin(
                math.radians(ang)
            )
            h = 6.0
            box = Polygon(
                [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]
            )
            if box.intersects(road) or box.buffer(1.0).intersects(existing):
                continue
            blocked = sum(box.intersects(p) for p in pairs)
            if (
                best is None
                or blocked > best[0]
                or (blocked == best[0] and r < best[1])
            ):
                best = (blocked, r, box)
    if best is None:
        return None, 0, 0
    f = site["frame"]
    corners = []
    for x, y in list(best[2].exterior.coords)[:4]:
        lon, lat = proj(x - offset[0], y - offset[1], inverse=True)
        corners.append(
            [
                (lon - f["longitude"]) * f["meters_per_deg_lon"],
                (lat - f["latitude"]) * f["meters_per_deg_lat"],
            ]
        )
    return corners, best[0], len(pairs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("junction_dir", type=Path)
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("--target", type=int, action="append", default=[])
    ap.add_argument("--scenarios", nargs="*", default=[])
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args()

    site = json.load(open(a.junction_dir / "unity_site.json"))
    meta = json.load(open(a.junction_dir / "scene_baseline" / "scene_meta.json"))
    ids = [b["id"] for b in meta["buildings"]]
    mat0 = {b["id"]: b["material"] for b in meta["buildings"]}
    proj_str, offset, *_ = load_net(NET)
    proj = Proj(proj_str)
    variants = []

    def add(name, ops):
        variants.append({"name": name, "ops": ops})

    seeds = range(1, a.seeds + 1)
    for frac in (10, 20, 30):
        for s in seeds:
            name = f"remove_{frac}_s{s}"
            sel = rng_for(name).choice(
                ids, size=round(len(ids) * frac / 100), replace=False
            )
            add(name, [{"op": "remove", "ids": sorted(int(i) for i in sel)}])
    for lvl in (20, 50):
        for sign, tag in ((-1, "m"), (1, "p")):
            add(
                f"height_bias_{tag}{lvl}",
                [{"op": "height", "factor": 1 + sign * lvl / 100}],
            )
        for s in seeds:
            name = f"height_noise_{lvl}_s{s}"
            fs = rng_for(name).uniform(1 - lvl / 100, 1 + lvl / 100, len(ids))
            add(
                name,
                [
                    {"op": "height", "ids": [i], "factor": float(f)}
                    for i, f in zip(ids, fs)
                ],
            )
    for d in (1, 2, 3):
        for s in seeds:
            name = f"shift_{d}m_s{s}"
            th = rng_for(name).uniform(0, 2 * math.pi, len(ids))
            add(
                name,
                [
                    {
                        "op": "move",
                        "ids": [i],
                        "dx": d * math.cos(t),
                        "dz": d * math.sin(t),
                    }
                    for i, t in zip(ids, th)
                ],
            )
    for sign, tag in ((-1, "m"), (1, "p")):
        add(f"scale_bias_{tag}10", [{"op": "scale", "factor": 1 + sign * 0.1}])
    for s in seeds:
        name = f"scale_noise_10_s{s}"
        fs = rng_for(name).uniform(0.9, 1.1, len(ids))
        add(
            name,
            [{"op": "scale", "ids": [i], "factor": float(f)} for i, f in zip(ids, fs)],
        )
    for m in MATERIALS:
        if any(v != m for v in mat0.values()):
            add(
                f"material_all_{m}",
                [
                    {
                        "op": "material",
                        "ids": [i for i in ids if mat0[i] != m],
                        "material": m,
                    }
                ],
            )
    for s in seeds:
        name = f"material_random_s{s}"
        ms = rng_for(name).choice(MATERIALS, len(ids))
        add(
            name,
            [
                {"op": "material", "ids": [i], "material": str(m)}
                for i, m in zip(ids, ms)
                if m != mat0[i]
            ],
        )
    for t in a.target:
        if t not in mat0:
            raise SystemExit(f"target {t} not in this scene")
        add("target_remove", [{"op": "remove", "ids": [t]}])
        add("target_height_m50", [{"op": "height", "ids": [t], "factor": 0.5}])
        add("target_height_p50", [{"op": "height", "ids": [t], "factor": 1.5}])

    phantom = None
    if a.scenarios:
        existing = unary_union([f[0] for f in footprints(site, proj, offset)])
        corners, blocked, total = phantom_box(
            site, proj, offset, a.x, a.y, a.scenarios, existing
        )
        if corners:
            add(
                "phantom",
                [
                    {
                        "op": "add",
                        "corners": corners,
                        "height": 10.0,
                        "material": "concrete",
                    }
                ],
            )
            phantom = {"blocked_pairs": blocked, "total_pairs": total}
    json.dump(
        {
            "junction": [a.x, a.y],
            "targets": a.target,
            "scenarios": a.scenarios,
            "phantom": phantom,
            "variants": variants,
        },
        open(a.out or a.junction_dir / "plan.json", "w"),
    )
    print(
        f"{len(variants)} variants -> {a.out or a.junction_dir / 'plan.json'}; phantom {phantom}"
    )


if __name__ == "__main__":
    main()
