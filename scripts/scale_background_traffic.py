#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Write background-traffic density variants of mined conflict scenarios.

For each scenario directory containing routes.rou.xml, writes
routes.bg<scale>.rou.xml next to it with the background vehicles (type
veh_background, as <vehicle> or <trip>) scaled by <scale>; the conflict pair
and every other vehicle are unchanged. Select a variant per run with the app's
--sumo-route-file flag, so runs at different densities stay paired by scenario.

  scale < 1  keeps an evenly spaced subset of the background vehicles (in
             departure order), e.g. 0.5 keeps every second one.
  scale > 1  adds copies of background vehicles with the same route (or trip
             endpoints) and departure time, new vehN ids, and
             departPos="random_free", so each copy starts at a free position
             instead of queuing behind the original.

SUMO's own --scale is not used because it can drop the conflict pair and names
clones "veh2.1", which the simulator's numeric vehicle ids cannot represent.

Usage:
    python3 scripts/scale_background_traffic.py scenarios/mined/rit --scales 0 0.5 2
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

BACKGROUND_TYPE = "veh_background"
VEHICLE_TAGS = ("vehicle", "trip")


def scale_label(scale: float) -> str:
    return f"{scale:g}"


def scaled_routes(text: str, scale: float) -> str:
    root = ET.fromstring(text)
    vehicles = [v for v in root if v.tag in VEHICLE_TAGS]
    background = sorted((v for v in vehicles if v.get("type") == BACKGROUND_TYPE),
                        key=lambda v: float(v.get("depart", "0")))
    if not background:
        raise ValueError(f"no vehicles of type {BACKGROUND_TYPE}")
    next_id = 1 + max(int(re.fullmatch(r"veh(\d+)", v.get("id")).group(1)) for v in vehicles)

    if scale < 1:
        # Keep vehicle i when the running quota floor((i + 1) * scale) increases.
        drop = [v for i, v in enumerate(background)
                if math.floor((i + 1) * scale + 1e-9) == math.floor(i * scale + 1e-9)]
        for v in drop:
            root.remove(v)
    elif scale > 1:
        extra = round(len(background) * scale) - len(background)
        for k in range(extra):
            copy = ET.fromstring(ET.tostring(background[k % len(background)]))
            copy.set("id", f"veh{next_id}")
            copy.set("departPos", "random_free")
            copy.tail = "\n  "
            next_id += 1
            root.append(copy)

    # SUMO expects vehicles sorted by departure time.
    others = [child for child in root if child.tag not in VEHICLE_TAGS]
    kept = sorted((child for child in root if child.tag in VEHICLE_TAGS),
                  key=lambda v: float(v.get("depart", "0")))
    for child in list(root):
        root.remove(child)
    for child in others + kept:
        child.tail = "\n  "
        root.append(child)
    if len(root):
        root[-1].tail = "\n"
    root.text = "\n  "
    return '<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding="unicode") + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("scenario_root", type=Path, help="directory containing scenario folders")
    parser.add_argument("--scales", type=float, nargs="+", required=True)
    args = parser.parse_args()

    routes = sorted(args.scenario_root.glob("*/routes.rou.xml"))
    if not routes:
        raise SystemExit(f"no */routes.rou.xml under {args.scenario_root}")
    for scale in args.scales:
        if scale < 0:
            raise SystemExit("scales must be nonnegative")
        for path in routes:
            out = path.with_name(f"routes.bg{scale_label(scale)}.rou.xml")
            out.write_text(scaled_routes(path.read_text(), scale))
            count = sum(1 for v in ET.parse(out).getroot()
                        if v.tag in VEHICLE_TAGS and v.get("type") == BACKGROUND_TYPE)
            print(f"{out}: {count} background vehicles")
    return 0


if __name__ == "__main__":
    sys.exit(main())
