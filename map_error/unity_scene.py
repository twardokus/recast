# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""
unity_scene.py

Overview

	Generates the DT map with Unity around a point of the SUMO network,
	applies map errors to its buildings, and saves the map and each error
	as a ray tracing scene plus screenshots. Unity runs in batch mode
	(DT/Assets/Editor/MapErrorStudy); the editor does not need to be open.
	Requires the Unity project (DT/), which is not included in this repository.

Usage

	python map_error/unity_scene.py OUT X Y [ERROR ...] [--size 800] [--plan FILE]

		python map_error/unity_scene.py D:/runs/demo 3414.66 385.11 "remove at 3420 395" "tall=height x1.5 30%"

	OUT is the output folder, created as given.

	X Y is the map centre in SUMO coordinates (scenarios/sumo/rit), --size
	the map side in metres (multiple of 400), --plan a JSON file of more
	variants (ErrorGenerator.cs ops, as written by pipeline/make_perturbations.py).

Errors

	Each ERROR is one variant, [NAME=]CHANGE [N%] [at X Y]: the change
	applies to every building, to a random N% of them, or to the building at
	X Y. NAME names its output folders; by default the text does
	("height x1.5 30%" -> height_x1.5_30pct).

		remove
		height x1.5            height above ground; x0.5-1.5 draws a factor per building
		scale x0.9             footprint about its centre; x0.9-1.1 as above
		move 3m                footprint, random direction per building
		material metal         concrete, brick, glass, metal, wood or random
		add 12x12x10 at X Y    a box building, width x depth x height in metres

	Random choices (which N%, factors from a range, directions, random
	materials) are seeded by the error's text: the same text gives the same
	result, different errors draw independently, and "#2", "#3", ... at the
	end gives another draw of the same error.

Outputs (in OUT)

	scene_baseline/      ray tracing scene of the generated map (Mitsuba XML + PLY, SUMO frame minus X Y)
	scenes/<NAME>/       the same after each error
	views/               screenshots before and after each error (see Capturer.cs)
	unity_site.json      generated buildings and terrain
	unity.log

Requirements

	An installed Unity editor signed in through Unity Hub (UNITY_EXE to select
	a specific installation), network access for terrain elevation, and Python with numpy,
	pyproj and psutil. Each run synchronizes DT/ to map_error/out/unity/DT
	while retaining the scratch project's import cache.
"""

import argparse
import gzip
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
import zlib
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import psutil
from pyproj import Proj

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
NET = REPO / "scenarios/sumo/rit/osm.net.xml.gz"
OSM = REPO / "scenarios/sumo/rit/osm_bbox.osm.xml.gz"
PROJECT = HERE / "out/unity/DT"
MATERIALS = ("concrete", "brick", "glass", "metal", "wood", "random")


def find_unity():
    override = os.environ.get("UNITY_EXE")
    if override:
        return str(Path(override).expanduser())
    executable = shutil.which("Unity") or shutil.which("unity")
    if executable:
        return executable
    if sys.platform == "win32":
        roots = [
            Path(os.environ.get("ProgramFiles", r"C:\Program Files"))
            / "Unity/Hub/Editor"
        ]
        pattern = "*/Editor/Unity.exe"
    elif sys.platform == "darwin":
        roots = [
            Path("/Applications/Unity/Hub/Editor"),
            Path("/Applications"),
            Path.home() / "Applications",
        ]
        pattern = "*/Unity.app/Contents/MacOS/Unity"
    else:
        roots = [Path.home() / "Unity/Hub/Editor", Path("/opt/unity/editors")]
        pattern = "*/Editor/Unity"
    candidates = [p for root in roots for p in root.glob(pattern) if p.is_file()]
    if not candidates:
        raise SystemExit("Unity editor not found; set UNITY_EXE to an installed editor")
    return str(
        max(candidates, key=lambda p: tuple(map(int, re.findall(r"\d+", str(p)))))
    )


def net_projection(net):
    with gzip.open(net, "rt") as f:
        loc = next(line for line in f if "<location" in line)
    offset = tuple(
        map(float, re.search(r'netOffset="([^"]+)"', loc).group(1).split(","))
    )
    proj = re.search(r'projParameter="([^"]+)"', loc).group(1)
    if "+proj=utm" not in proj or "+south" in proj:
        raise SystemExit(f"unsupported SUMO projection: {proj}")
    return Proj(proj), offset, int(re.search(r"\+zone=(\d+)", proj).group(1))


def overpass_json(osm, dst):

    with gzip.open(osm, "rb") as f:
        root = ET.parse(f).getroot()
    tags = lambda el: {t.get("k"): t.get("v") for t in el.iter("tag")}
    geom = lambda pts: [{"lat": a, "lon": b} for a, b in pts]
    nodes, ways, elements = {}, {}, []
    for n in root.iter("node"):
        nodes[n.get("id")] = (float(n.get("lat")), float(n.get("lon")))
        if tags(n):
            elements.append(
                {
                    "type": "node",
                    "id": int(n.get("id")),
                    "lat": nodes[n.get("id")][0],
                    "lon": nodes[n.get("id")][1],
                    "tags": tags(n),
                }
            )
    for w in root.iter("way"):
        ways[w.get("id")] = [
            nodes[nd.get("ref")] for nd in w.iter("nd") if nd.get("ref") in nodes
        ]
        if tags(w) and len(ways[w.get("id")]) >= 2:
            elements.append(
                {
                    "type": "way",
                    "id": int(w.get("id")),
                    "geometry": geom(ways[w.get("id")]),
                    "tags": tags(w),
                }
            )
    for r in root.iter("relation"):
        members = [
            {
                "type": "way",
                "ref": int(m.get("ref")),
                "role": m.get("role"),
                "geometry": geom(ways[m.get("ref")]),
            }
            for m in r.iter("member")
            if m.get("type") == "way" and m.get("ref") in ways
        ]
        elements.append(
            {
                "type": "relation",
                "id": int(r.get("id")),
                "members": members,
                "tags": tags(r),
            }
        )
    dst.write_text(json.dumps({"elements": elements}))


def prepare_project():
    src = REPO / "DT"
    PROJECT.mkdir(parents=True, exist_ok=True)
    editor = PROJECT / "Assets/Editor"
    if editor.is_symlink() or (
        os.name == "nt"
        and editor.exists()
        and os.path.realpath(editor).casefold() != os.path.abspath(editor).casefold()
    ):
        if os.name == "nt":
            os.rmdir(editor)
        else:
            editor.unlink()
    for name in ("Assets", "Packages", "ProjectSettings"):
        source, destination = src / name, PROJECT / name
        if destination.exists():
            for path in sorted(
                destination.rglob("*"), key=lambda p: len(p.parts), reverse=True
            ):
                if not (source / path.relative_to(destination)).exists():
                    if path.is_dir() and not path.is_symlink():
                        path.rmdir()
                    else:
                        path.unlink()
        shutil.copytree(source, destination, dirs_exist_ok=True)


def parse_error(text, to_unity):

    words = text.split()
    kind = words[0] if words else ""
    if kind not in ("remove", "height", "scale", "move", "material", "add"):
        raise SystemExit(
            f"{text!r}: starts with remove, height, scale, move, material or add"
        )
    op, at, size = (
        {"op": kind, "seed": zlib.crc32(text.encode()) & 0x7FFFFFFF},
        None,
        None,
    )
    if "at" in words:
        i = words.index("at")
        at = tuple(map(float, words[i + 1 : i + 3]))
        del words[i : i + 3]
    for w in words[1:]:
        if re.fullmatch(r"#\d+", w):
            continue
        if w.endswith("%") and kind != "add":
            op["fraction"] = float(w[:-1]) / 100
        elif kind in ("height", "scale") and w.startswith("x"):
            lo, _, hi = w[1:].partition("-")
            op.update(
                {"range": [float(lo), float(hi)]} if hi else {"factor": float(lo)}
            )
        elif kind == "move" and w.endswith("m"):
            op["distance"] = float(w[:-1])
        elif kind == "material" and w in MATERIALS:
            op["material"] = w
        elif kind == "add" and w.count("x") == 2:
            size = tuple(map(float, w.split("x")))
        else:
            raise SystemExit(f"{text!r}: cannot read {w!r}")
    need = {
        "height": "factor",
        "scale": "factor",
        "move": "distance",
        "material": "material",
    }.get(kind)
    if need and need not in op and "range" not in op:
        raise SystemExit(f"{text!r}: missing the amount, see the Errors section")
    if kind == "add":
        if not (at and size):
            raise SystemExit(f"{text!r}: add needs WxDxH and at X Y")
        (x, y), (w, d, h) = at, size
        return {
            "op": "add",
            "corners": [
                to_unity(x + u, y + v)
                for u, v in (
                    (-w / 2, -d / 2),
                    (w / 2, -d / 2),
                    (w / 2, d / 2),
                    (-w / 2, d / 2),
                )
            ],
            "height": h,
            "material": "concrete",
        }
    if at:
        op["at"] = to_unity(*at)
    return op


def run_unity(cmd, log, silent_min=8, hard_min=90):

    if log.exists():
        log.unlink()
    start = last = time.time()
    proc = subprocess.Popen(cmd + ["-logFile", str(log)])
    pos = size = 0
    while proc.poll() is None:
        time.sleep(5)
        if log.exists() and log.stat().st_size != size:
            size, last = log.stat().st_size, time.time()
            with open(log, errors="ignore") as f:
                f.seek(pos)
                chunk = f.read()
                pos = f.tell()
            for line in chunk.splitlines():
                if (
                    line.startswith("[MapErrorStudy]")
                    or "No valid Unity Editor license" in line
                ):
                    print(f"[{(time.time() - start) / 60:5.1f} min] {line}", flush=True)
        if time.time() - last > silent_min * 60 or time.time() - start > hard_min * 60:
            print("Unity log silent or run too long, stopping Unity", flush=True)
            for p in psutil.Process(proc.pid).children(recursive=True) + [
                psutil.Process(proc.pid)
            ]:
                p.kill()
            return 3
    return proc.returncode


def main():
    ap = argparse.ArgumentParser(
        description="DT map + map errors -> ray tracing scenes and screenshots (details in the module docstring)"
    )
    ap.add_argument("out", type=Path)
    ap.add_argument("x", type=float)
    ap.add_argument("y", type=float)
    ap.add_argument("errors", nargs="*", metavar="ERROR")
    ap.add_argument("--size", type=float, default=800)
    ap.add_argument("--plan", type=Path)
    a = ap.parse_intermixed_args()
    if a.size % 400:
        raise SystemExit("--size must be a multiple of 400")
    unity = find_unity()
    if not Path(unity).is_file():
        raise SystemExit(f"Unity editor not found at {unity}; set UNITY_EXE")

    proj, offset, zone = net_projection(NET)
    lon, lat = (
        round(v, 7) for v in proj(a.x - offset[0], a.y - offset[1], inverse=True)
    )

    lat0, lon0 = float(np.float32(lat)), float(np.float32(lon))
    m_lon = 111_320.0 * float(np.cos(np.float32(lat0) * np.float32(math.pi / 180)))

    def to_unity(x, y):
        lo, la = proj(x - offset[0], y - offset[1], inverse=True)
        return [(lo - lon0) * m_lon, (la - lat0) * 111_320.0]

    variants = json.load(open(a.plan))["variants"] if a.plan else []
    for e in a.errors:
        name, _, spec = e.rpartition("=")
        name = name or re.sub(r"[^A-Za-z0-9.\-]+", "_", spec.replace("%", "pct")).strip(
            "_"
        )
        variants.append({"name": name, "ops": [parse_error(spec, to_unity)]})

    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    overpass_json(OSM, out / "osm.json")
    prepare_project()
    job = {
        "osm_json": str(out / "osm.json"),
        "latitude": lat,
        "longitude": lon,
        "size": a.size,
        "net_offset": list(offset),
        "utm_zone": zone,
        "origin": [a.x, a.y],
        "variants": variants,
    }
    (out / "job.json").write_text(json.dumps(job, indent=1))
    cmd = [
        unity,
        "-batchmode",
        "-projectPath",
        str(PROJECT),
        "-executeMethod",
        "MapErrorStudy.Batch.Run",
        "-job",
        str(out / "job.json"),
        "-outDir",
        str(out),
    ]
    sys.exit(run_unity(cmd, out / "unity.log"))


if __name__ == "__main__":
    main()
