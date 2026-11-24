#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Build a small SUMO/OSM-aligned Sionna validation scene.

Default mode uses the Bailey SUMO scenario (sumo_scenarios/sumo_scenarios/bailey/), which is
not included in this repository; pass another network or use OSM download mode. Optional OSM download
mode uses SUMO's osmGet.py/osmBuild.py tools and writes everything under
``sionna-testing/osm-artifacts``.
"""

from __future__ import annotations

import argparse
import csv
import gzip
import html
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", str(Path(__file__).resolve().parents[1] / "sionna-testing" / "osm-artifacts" / "cache" / "matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection


from repo_paths import REPO_ROOT, display_path, relative_to_file, sionna_python, sumo_binary, sumo_tool
DEFAULT_BAILEY = REPO_ROOT / "sumo_scenarios" / "sumo_scenarios" / "bailey"
ROOT = REPO_ROOT / "sionna-testing" / "osm-artifacts"
SCENE_DIR = ROOT / "scene"
MESH_DIR = SCENE_DIR / "meshes"
TABLE_DIR = ROOT / "tables"
PLOT_DIR = ROOT / "plots"
RUN_DIR = ROOT / "sumo"
SUMO_REAL_DIR = ROOT / "sumo_real"
LIGHT_SPEED = 299_792_458.0


def run(cmd: list[str], *, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(cmd))
    subprocess.run(cmd, cwd=REPO_ROOT, check=True, env=env)


def open_xml(path: Path):
    if path.suffix == ".gz":
        return gzip.open(path, "rt", errors="ignore")
    return path.open("rt", errors="ignore")


def parse_shape(value: str) -> list[tuple[float, float]]:
    pts = []
    for token in value.split():
        x, y = token.split(",")[:2]
        pts.append((float(x), float(y)))
    return pts


def dist(a: tuple[float, float], b: tuple[float, float]) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(points: list[tuple[float, float]]) -> float:
    return sum(dist(points[i], points[i + 1]) for i in range(len(points) - 1))


def interp(points: list[tuple[float, float]], s: float) -> tuple[float, float]:
    if s <= 0:
        return points[0]
    remaining = s
    for a, b in zip(points, points[1:]):
        seg = dist(a, b)
        if remaining <= seg:
            if seg <= 1e-9:
                return a
            u = remaining / seg
            return (a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]))
        remaining -= seg
    return points[-1]


def nearest_s(points: list[tuple[float, float]], target: tuple[float, float]) -> float:
    best_s = 0.0
    best_d = float("inf")
    s0 = 0.0
    for a, b in zip(points, points[1:]):
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        if seg2 <= 1e-9:
            continue
        u = max(0.0, min(1.0, ((target[0] - ax) * dx + (target[1] - ay) * dy) / seg2))
        px, py = ax + u * dx, ay + u * dy
        d = math.hypot(px - target[0], py - target[1])
        if d < best_d:
            best_d = d
            best_s = s0 + u * math.sqrt(seg2)
        s0 += math.sqrt(seg2)
    return best_s


def polygon_centroid(points: list[tuple[float, float]]) -> tuple[float, float]:
    if not points:
        return (0.0, 0.0)
    return (sum(x for x, _ in points) / len(points), sum(y for _, y in points) / len(points))


def polygon_area(points: list[tuple[float, float]]) -> float:
    if len(points) < 3:
        return 0.0
    area = 0.0
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        area += x1 * y2 - x2 * y1
    return abs(area) * 0.5


def load_net(path: Path) -> tuple[ET.Element, list[dict]]:
    root = ET.parse(open_xml(path)).getroot()
    lanes = []
    for edge in root.findall("edge"):
        if edge.get("function"):
            continue
        for lane in edge.findall("lane"):
            points = parse_shape(lane.get("shape", ""))
            if len(points) < 2:
                continue
            length = path_length(points)
            if length < 25:
                continue
            dx = points[-1][0] - points[0][0]
            dy = points[-1][1] - points[0][1]
            lanes.append({
                "edge_id": edge.get("id", ""),
                "lane_id": lane.get("id", ""),
                "points": points,
                "length": length,
                "angle": math.degrees(math.atan2(dy, dx)),
            })
    return root, lanes


def load_buildings(path: Path) -> tuple[ET.Element, list[dict]]:
    root = ET.parse(open_xml(path)).getroot()
    buildings = []
    for poly in root.findall("poly"):
        typ = poly.get("type", "")
        if not typ.startswith("building"):
            continue
        points = parse_shape(poly.get("shape", ""))
        if len(points) < 3:
            continue
        cx, cy = polygon_centroid(points)
        buildings.append({
            "id": poly.get("id", ""),
            "type": typ,
            "points": points,
            "centroid": (cx, cy),
            "area": polygon_area(points),
        })
    return root, buildings


def choose_center(lanes: list[dict], buildings: list[dict], requested: tuple[float, float] | None, radius_m: float) -> tuple[float, float]:
    if requested:
        return requested

    candidates: list[tuple[int, float, tuple[float, float]]] = []
    sample_points = []
    for lane in lanes:
        for point in lane["points"]:
            sample_points.append(point)
    for point in sample_points[:: max(1, len(sample_points) // 400)]:
        bcount = sum(1 for b in buildings if dist(b["centroid"], point) <= radius_m)
        candidates.append((bcount, -abs(point[0] - 3200.0), point))
    if not candidates:
        raise SystemExit("Could not choose an ROI center: no lane points found")
    return max(candidates)[2]


def choose_vehicle_lanes(lanes: list[dict], center: tuple[float, float], radius_m: float) -> tuple[dict, dict]:
    nearby = []
    for lane in lanes:
        min_d = min(dist(p, center) for p in lane["points"])
        if min_d <= min(50.0, radius_m / 3.0):
            nearby.append((min_d, lane))
    nearby.sort(key=lambda x: (-x[1]["length"], x[0]))
    if len(nearby) < 2:
        raise SystemExit("Could not find two nearby lanes for vehicle trajectories")

    best_pair = None
    best_score = -1.0
    for _, a in nearby[:20]:
        for _, b in nearby[:20]:
            if a is b:
                continue
            delta = abs((a["angle"] - b["angle"] + 180.0) % 360.0 - 180.0)
            # Prefer non-parallel, non-opposite directions.
            score = min(delta, 180.0 - delta) + min(a["length"], b["length"]) * 0.01
            if score > best_score:
                best_score = score
                best_pair = (a, b)
    if best_pair is None:
        raise SystemExit("Could not select vehicle lanes")
    return best_pair


def write_scene(buildings: list[dict], center: tuple[float, float], radius_m: float, max_buildings: int) -> Path:
    SCENE_DIR.mkdir(parents=True, exist_ok=True)
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    selected = [
        b for b in buildings
        if dist(b["centroid"], center) <= radius_m and b["area"] >= 8.0
    ]
    selected.sort(key=lambda b: dist(b["centroid"], center))
    selected = selected[:max_buildings]

    mesh_entries = []
    for idx, building in enumerate(selected):
        rel_points = [(x - center[0], y - center[1]) for x, y in building["points"]]
        height = 8.0 + min(18.0, math.sqrt(building["area"]) * 0.35)
        mesh_name = f"building_{idx:03d}.ply"
        write_extruded_polygon(MESH_DIR / mesh_name, rel_points, height)
        mesh_entries.append((idx, mesh_name, building, height))

    xml = [
        '<scene version="2.1.0">',
        '    <bsdf type="itu-radio-material" id="building-concrete">',
        '        <string name="type" value="concrete"/>',
        '        <float name="thickness" value="0.3"/>',
        '    </bsdf>',
        "",
    ]
    for idx, mesh_name, _, _ in mesh_entries:
        xml.extend([
            f'    <shape type="ply" id="building-{idx:03d}">',
            f'        <string name="filename" value="meshes/{mesh_name}"/>',
            '        <boolean name="face_normals" value="true"/>',
            '        <ref id="building-concrete" name="bsdf"/>',
            '    </shape>',
            "",
        ])
    xml.append("</scene>")
    scene = SCENE_DIR / "bailey_osm_scene.xml"
    scene.write_text("\n".join(xml) + "\n")

    inventory = TABLE_DIR / "selected_buildings.csv"
    TABLE_DIR.mkdir(parents=True, exist_ok=True)
    with inventory.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["mesh", "osm_id", "type", "centroid_x", "centroid_y", "area_m2", "height_m"])
        writer.writeheader()
        for idx, mesh_name, building, height in mesh_entries:
            writer.writerow({
                "mesh": mesh_name,
                "osm_id": building["id"],
                "type": building["type"],
                "centroid_x": f"{building['centroid'][0]:.3f}",
                "centroid_y": f"{building['centroid'][1]:.3f}",
                "area_m2": f"{building['area']:.3f}",
                "height_m": f"{height:.3f}",
            })
    return scene


def write_extruded_polygon(path: Path, points: list[tuple[float, float]], height: float) -> None:
    # Drop duplicate final point if present.
    if len(points) >= 2 and dist(points[0], points[-1]) < 1e-6:
        points = points[:-1]
    n = len(points)
    vertices = [(x, y, 0.0) for x, y in points] + [(x, y, height) for x, y in points]
    faces: list[tuple[int, int, int]] = []
    # Bottom and top fan triangulation. Good enough for small OSM footprints.
    for i in range(1, n - 1):
        faces.append((0, i + 1, i))
        faces.append((n, n + i, n + i + 1))
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, n + j))
        faces.append((i, n + j, n + i))
    lines = [
        "ply",
        "format ascii 1.0",
        f"element vertex {len(vertices)}",
        "property float x",
        "property float y",
        "property float z",
        f"element face {len(faces)}",
        "property list uchar int vertex_indices",
        "end_header",
    ]
    lines.extend(f"{x:.6f} {y:.6f} {z:.6f}" for x, y, z in vertices)
    lines.extend("3 " + " ".join(str(v) for v in face) for face in faces)
    path.write_text("\n".join(lines) + "\n")


def write_trajectories(lane_a: dict, lane_b: dict, center: tuple[float, float], duration_s: float, dt_s: float) -> Path:
    TABLE_DIR.mkdir(parents=True, exist_ok=True)
    out = TABLE_DIR / "bailey_v2v_trajectories.csv"
    fieldnames = [
        "time", "vehicle_id", "latitude", "longitude", "sim_x", "sim_y", "edge_id", "lane_id",
        "lane_index", "lane_pos", "local_x", "local_y", "speed", "heading", "true_vx", "true_vy",
        "est_x", "est_y", "est_vx", "est_vy", "updated",
    ]

    def rows_for_vehicle(vehicle_id: int, lane: dict) -> list[dict]:
        speed = 8.0
        center_s = nearest_s(lane["points"], center)
        total = lane["length"]
        start_s = max(0.0, min(total - speed * duration_s, center_s - speed * duration_s * 0.5))
        if start_s < 0:
            start_s = 0.0
        rows = []
        steps = int(round(duration_s / dt_s)) + 1
        previous = None
        for i in range(steps):
            t = i * dt_s
            s = min(total, start_s + speed * t)
            x, y = interp(lane["points"], s)
            if previous:
                vx = (x - previous[0]) / dt_s
                vy = (y - previous[1]) / dt_s
            else:
                x2, y2 = interp(lane["points"], min(total, s + 1.0))
                vx = (x2 - x) * speed
                vy = (y2 - y) * speed
            heading = math.degrees(math.atan2(vx, vy)) if (abs(vx) + abs(vy)) > 1e-9 else 0.0
            previous = (x, y)
            rows.append({
                "time": f"{t:.2f}",
                "vehicle_id": vehicle_id,
                "latitude": 0,
                "longitude": 0,
                "sim_x": f"{x - center[0]:.6f}",
                "sim_y": f"{y - center[1]:.6f}",
                "edge_id": lane["edge_id"],
                "lane_id": lane["lane_id"],
                "lane_index": 0,
                "lane_pos": f"{s:.6f}",
                "local_x": f"{x - center[0]:.6f}",
                "local_y": f"{y - center[1]:.6f}",
                "speed": f"{speed:.3f}",
                "heading": f"{heading:.3f}",
                "true_vx": f"{vx:.6f}",
                "true_vy": f"{vy:.6f}",
                "est_x": f"{x - center[0]:.6f}",
                "est_y": f"{y - center[1]:.6f}",
                "est_vx": f"{vx:.6f}",
                "est_vy": f"{vy:.6f}",
                "updated": 1,
            })
        return rows

    rows = rows_for_vehicle(0, lane_a) + rows_for_vehicle(1, lane_b)
    rows.sort(key=lambda r: (float(r["time"]), int(r["vehicle_id"])))
    with out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return out


def trajectory_fieldnames() -> list[str]:
    return [
        "time", "vehicle_id", "latitude", "longitude", "sim_x", "sim_y", "edge_id", "lane_id",
        "lane_index", "lane_pos", "local_x", "local_y", "speed", "heading", "true_vx", "true_vy",
        "est_x", "est_y", "est_vx", "est_vy", "updated",
    ]


def choose_broadcast_lanes(lanes: list[dict], center: tuple[float, float], radius_m: float, count: int) -> list[dict]:
    candidates = []
    preferred = []
    for lane in lanes:
        lane_center_s = nearest_s(lane["points"], center)
        lane_center = interp(lane["points"], lane_center_s)
        d = dist(lane_center, center)
        if d <= min(radius_m * 0.75, 120.0):
            item = (d, lane)
            candidates.append(item)
            if lane_center_s >= 25.0 and lane["length"] - lane_center_s >= 25.0:
                preferred.append(item)
    candidates.sort(key=lambda item: (item[0], -item[1]["length"]))
    preferred.sort(key=lambda item: (item[0], -item[1]["length"]))
    if len(candidates) < count:
        raise SystemExit(f"Could not find {count} nearby lanes for the broadcast scenario")

    selected: list[dict] = []
    used_edges: set[str] = set()
    ordered_candidates = preferred + [item for item in candidates if item not in preferred]
    for _, lane in ordered_candidates:
        if lane["edge_id"] in used_edges and len(candidates) - len(selected) > count:
            continue
        selected.append(lane)
        used_edges.add(lane["edge_id"])
        if len(selected) == count:
            break
    return selected


def write_broadcast_trajectories(lanes_for_vehicles: list[dict],
                                 center: tuple[float, float],
                                 duration_s: float,
                                 dt_s: float,
                                 output: Path | None = None) -> Path:
    TABLE_DIR.mkdir(parents=True, exist_ok=True)
    out = output or (TABLE_DIR / "bailey_broadcast_trajectories.csv")
    fieldnames = trajectory_fieldnames()
    speed = 5.0
    offsets = [0.0, 72.0, -78.0, 112.0, -118.0, 145.0, -145.0, 170.0]
    rows = []

    for vehicle_id, lane in enumerate(lanes_for_vehicles):
        total = lane["length"]
        center_s = nearest_s(lane["points"], center)
        start_s = max(0.0, min(total - 1.0, center_s + offsets[vehicle_id % len(offsets)]))
        previous = None
        steps = int(round(duration_s / dt_s)) + 1
        for i in range(steps):
            t = i * dt_s
            s = min(total, start_s + speed * t)
            x, y = interp(lane["points"], s)
            if previous:
                vx = (x - previous[0]) / dt_s
                vy = (y - previous[1]) / dt_s
            else:
                x2, y2 = interp(lane["points"], min(total, s + 1.0))
                vx = (x2 - x) * speed
                vy = (y2 - y) * speed
            previous = (x, y)
            heading = math.degrees(math.atan2(vx, vy)) if (abs(vx) + abs(vy)) > 1e-9 else 0.0
            rows.append({
                "time": f"{t:.2f}",
                "vehicle_id": vehicle_id,
                "latitude": 0,
                "longitude": 0,
                "sim_x": f"{x - center[0]:.6f}",
                "sim_y": f"{y - center[1]:.6f}",
                "edge_id": lane["edge_id"],
                "lane_id": lane["lane_id"],
                "lane_index": 0,
                "lane_pos": f"{s:.6f}",
                "local_x": f"{x - center[0]:.6f}",
                "local_y": f"{y - center[1]:.6f}",
                "speed": f"{speed:.3f}",
                "heading": f"{heading:.3f}",
                "true_vx": f"{vx:.6f}",
                "true_vy": f"{vy:.6f}",
                "est_x": f"{x - center[0]:.6f}",
                "est_y": f"{y - center[1]:.6f}",
                "est_vx": f"{vx:.6f}",
                "est_vy": f"{vy:.6f}",
                "updated": 1,
            })

    rows.sort(key=lambda r: (float(r["time"]), int(r["vehicle_id"])))
    with out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return out


def write_metadata(scenario_dir: Path,
                   center: tuple[float, float],
                   radius_m: float,
                   lane_a: dict,
                   lane_b: dict,
                   scene: Path,
                   trajectories: Path,
                   channel: Path | None = None) -> Path:
    TABLE_DIR.mkdir(parents=True, exist_ok=True)
    out = TABLE_DIR / "bailey_osm_scene_metadata.csv"
    rows = [
        ("source_scenario_dir", display_path(scenario_dir)),
        ("crop_center_x", f"{center[0]:.3f}"),
        ("crop_center_y", f"{center[1]:.3f}"),
        ("crop_radius_m", f"{radius_m:.3f}"),
        ("vehicle_0_edge_id", lane_a["edge_id"]),
        ("vehicle_0_lane_id", lane_a["lane_id"]),
        ("vehicle_1_edge_id", lane_b["edge_id"]),
        ("vehicle_1_lane_id", lane_b["lane_id"]),
        ("scene_xml", str(scene.relative_to(REPO_ROOT))),
        ("trajectories_csv", str(trajectories.relative_to(REPO_ROOT))),
    ]
    if channel is not None:
        rows.append(("channel_csv", str(channel.relative_to(REPO_ROOT))))
    with out.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["parameter", "value"])
        writer.writerows(rows)
    return out


def generate_channel(scene: Path,
                     trajectories: Path,
                     interval_ms: int,
                     max_distance_m: float,
                     output: Path | None = None,
                     sender_id: int | None = None) -> Path:
    out = output or (TABLE_DIR / "bailey_sionna_channel.csv")
    py = sionna_python()
    generator = REPO_ROOT / "tools" / "generate_sionna_channel_replay.py"
    env = os.environ.copy()
    env["MPLCONFIGDIR"] = str(ROOT / "cache" / "matplotlib")
    env["DRJIT_CACHE_DIR"] = str(ROOT / "cache" / "drjit")
    cmd = [
        str(py), "-B", str(generator),
        "--mode", "sionna",
        "--scene", str(scene),
        "--trajectories", str(trajectories),
        "--output", str(out),
        "--coordinate-source", "local",
        "--interval-ms", str(interval_ms),
        "--max-distance-m", str(max_distance_m),
        "--samples-per-src", "1000",
        "--max-depth", "1",
        "--no-refraction",
    ]
    if sender_id is not None:
        cmd.extend(["--sender-id", str(sender_id)])
    run(cmd, env=env)
    return out


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def as_float(row: dict[str, str], key: str) -> float:
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return math.nan


def as_int(row: dict[str, str], key: str) -> int:
    return int(float(row.get(key, "0") or 0))


def channel_noise_floor_dbm(bandwidth_hz: float = 10e6, temperature_k: float = 293.0, noise_figure_db: float = 9.0) -> float:
    boltzmann = 1.380649e-23
    watts = boltzmann * temperature_k * bandwidth_hz
    return 10.0 * math.log10(watts / 1e-3) + noise_figure_db


def free_space_gain_db(distance_m: float, frequency_hz: float = 5.92e9) -> float:
    d = max(distance_m, 1.0)
    wavelength = LIGHT_SPEED / frequency_hz
    return -20.0 * math.log10(4.0 * math.pi * d / wavelength)


def packet_success_probability(rss_dbm: float, sensitivity_dbm: float = -90.0, transition_db: float = 1.5) -> float:
    if not math.isfinite(rss_dbm):
        return 0.0
    x = (rss_dbm - sensitivity_dbm) / transition_db
    return 1.0 / (1.0 + math.exp(-x))


def trajectory_pairs(trajectories: Path, interval_ms: int) -> list[tuple[float, dict[str, str], dict[str, str], float]]:
    rows = read_csv(trajectories)
    by_time: dict[int, dict[int, dict[str, str]]] = {}
    for row in rows:
        t = as_float(row, "time")
        vid = as_int(row, "vehicle_id")
        if not math.isfinite(t):
            continue
        time_ms = int(round(t * 1000.0))
        if interval_ms > 0 and time_ms % interval_ms != 0:
            continue
        by_time.setdefault(time_ms, {})[vid] = row

    pairs = []
    for time_ms in sorted(by_time):
        epoch = by_time[time_ms]
        if 0 not in epoch or 1 not in epoch:
            continue
        a = epoch[0]
        b = epoch[1]
        dx = as_float(a, "local_x") - as_float(b, "local_x")
        dy = as_float(a, "local_y") - as_float(b, "local_y")
        d = math.sqrt(dx * dx + dy * dy)
        pairs.append((time_ms / 1000.0, a, b, d))
    return pairs


def trajectory_broadcast_links(trajectories: Path, interval_ms: int, sender_id: int = 0) -> list[tuple[float, dict[str, str], dict[str, str], float]]:
    rows = read_csv(trajectories)
    by_time: dict[int, dict[int, dict[str, str]]] = {}
    for row in rows:
        t = as_float(row, "time")
        vid = as_int(row, "vehicle_id")
        if not math.isfinite(t):
            continue
        time_ms = int(round(t * 1000.0))
        if interval_ms > 0 and time_ms % interval_ms != 0:
            continue
        by_time.setdefault(time_ms, {})[vid] = row

    links = []
    for time_ms in sorted(by_time):
        epoch = by_time[time_ms]
        if sender_id not in epoch:
            continue
        tx = epoch[sender_id]
        for rx_id in sorted(epoch):
            if rx_id == sender_id:
                continue
            rx = epoch[rx_id]
            dx = as_float(tx, "local_x") - as_float(rx, "local_x")
            dy = as_float(tx, "local_y") - as_float(rx, "local_y")
            links.append((time_ms / 1000.0, tx, rx, math.sqrt(dx * dx + dy * dy)))
    return links


def write_baseline_channels(trajectories: Path, interval_ms: int, output: Path | None = None, sender_id: int = 0) -> Path:
    output = output or (TABLE_DIR / "bailey_baseline_channels.csv")
    output.parent.mkdir(parents=True, exist_ok=True)
    rng = __import__("random").Random(20260616)
    tx_power_dbm = 23.0
    noise_dbm = channel_noise_floor_dbm()
    rician_k_db = 6.0
    rician_k = 10.0 ** (rician_k_db / 10.0)

    def rayleigh_fading_db() -> float:
        u = max(rng.random(), 1e-12)
        amplitude = math.sqrt(-math.log(u))
        return 20.0 * math.log10(max(amplitude, 1e-12))

    def rician_fading_db() -> float:
        sigma = math.sqrt(1.0 / (2.0 * (rician_k + 1.0)))
        los = math.sqrt(rician_k / (rician_k + 1.0))
        real = los + rng.gauss(0.0, sigma)
        imag = rng.gauss(0.0, sigma)
        return 20.0 * math.log10(max(math.hypot(real, imag), 1e-12))

    with output.open("w", newline="") as f:
        fieldnames = [
            "time", "model", "sender_id", "receiver_id", "delivered", "distance_m",
            "path_gain_db", "rss_dbm", "sinr_db", "packet_success_probability", "detail",
        ]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for time_s, tx_row, rx_row, distance_m in trajectory_broadcast_links(trajectories, interval_ms, sender_id):
            fspl = free_space_gain_db(distance_m)
            models = [
                ("fspl", fspl, "deterministic free-space path loss"),
                ("rayleigh_seeded", fspl + rayleigh_fading_db(), "seed=20260616; fspl plus Rayleigh flat fading"),
                ("rician_k6_seeded", fspl + rician_fading_db(), "seed=20260616; fspl plus Rician flat fading K=6 dB"),
            ]
            for model, gain_db, detail in models:
                rss_dbm = tx_power_dbm + gain_db
                psr = packet_success_probability(rss_dbm)
                writer.writerow({
                    "time": f"{time_s:.3f}",
                    "model": model,
                    "sender_id": as_int(tx_row, "vehicle_id"),
                    "receiver_id": as_int(rx_row, "vehicle_id"),
                    "delivered": int(psr >= 0.5),
                    "distance_m": f"{distance_m:.6f}",
                    "path_gain_db": f"{gain_db:.6f}",
                    "rss_dbm": f"{rss_dbm:.6f}",
                    "sinr_db": f"{rss_dbm - noise_dbm:.6f}",
                    "packet_success_probability": f"{psr:.6f}",
                    "detail": detail,
                })
    return output


def point_in_polygon(point: tuple[float, float], polygon: list[tuple[float, float]]) -> bool:
    x, y = point
    inside = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if ((yi > y) != (yj > y)) and x < (xj - xi) * (y - yi) / max(yj - yi, 1e-12) + xi:
            inside = not inside
        j = i
    return inside


def orient(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def on_segment(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> bool:
    return (
        min(a[0], c[0]) - 1e-9 <= b[0] <= max(a[0], c[0]) + 1e-9
        and min(a[1], c[1]) - 1e-9 <= b[1] <= max(a[1], c[1]) + 1e-9
    )


def segments_intersect(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float], d: tuple[float, float]) -> bool:
    o1 = orient(a, b, c)
    o2 = orient(a, b, d)
    o3 = orient(c, d, a)
    o4 = orient(c, d, b)
    if o1 * o2 < 0.0 and o3 * o4 < 0.0:
        return True
    if abs(o1) < 1e-9 and on_segment(a, c, b):
        return True
    if abs(o2) < 1e-9 and on_segment(a, d, b):
        return True
    if abs(o3) < 1e-9 and on_segment(c, a, d):
        return True
    if abs(o4) < 1e-9 and on_segment(c, b, d):
        return True
    return False


def segment_hits_polygon(a: tuple[float, float], b: tuple[float, float], polygon: list[tuple[float, float]]) -> bool:
    if point_in_polygon(a, polygon) or point_in_polygon(b, polygon):
        return True
    for p, q in zip(polygon, polygon[1:] + polygon[:1]):
        if segments_intersect(a, b, p, q):
            return True
    return False


def write_topdown_los(trajectories: Path,
                      buildings: list[dict],
                      center: tuple[float, float],
                      radius_m: float,
                      interval_ms: int,
                      output: Path | None = None,
                      sender_id: int = 0) -> Path:
    selected = [
        b for b in buildings
        if dist(b["centroid"], center) <= radius_m and b["area"] >= 8.0
    ]
    selected.sort(key=lambda b: dist(b["centroid"], center))
    out = output or (TABLE_DIR / "bailey_topdown_los.csv")
    with out.open("w", newline="") as f:
        fieldnames = ["time", "sender_id", "receiver_id", "clear", "blocking_building_count", "blocking_building_ids"]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for time_s, tx_row, rx_row, _ in trajectory_broadcast_links(trajectories, interval_ms, sender_id):
            a = (as_float(tx_row, "local_x"), as_float(tx_row, "local_y"))
            b = (as_float(rx_row, "local_x"), as_float(rx_row, "local_y"))
            blockers = []
            for building in selected:
                polygon = [(x - center[0], y - center[1]) for x, y in building["points"]]
                if segment_hits_polygon(a, b, polygon):
                    blockers.append(building["id"])
            writer.writerow({
                "time": f"{time_s:.3f}",
                "sender_id": as_int(tx_row, "vehicle_id"),
                "receiver_id": as_int(rx_row, "vehicle_id"),
                "clear": int(not blockers),
                "blocking_building_count": len(blockers),
                "blocking_building_ids": ";".join(blockers[:8]),
            })
    return out


def write_validation_summary(channel: Path,
                             baseline: Path,
                             topdown_los: Path,
                             output: Path,
                             label: str,
                             sender_id: int = 0,
                             receiver_id: int | None = 1) -> Path:
    sionna = [
        r for r in read_csv(channel)
        if as_int(r, "sender_id") == sender_id and (receiver_id is None or as_int(r, "receiver_id") == receiver_id)
    ]
    by_model: dict[str, dict[tuple[float, int], dict[str, str]]] = {}
    for row in read_csv(baseline):
        if as_int(row, "sender_id") != sender_id:
            continue
        if receiver_id is not None and as_int(row, "receiver_id") != receiver_id:
            continue
        by_model.setdefault(row.get("model", ""), {})[(as_float(row, "time"), as_int(row, "receiver_id"))] = row
    los_rows = [
        r for r in read_csv(topdown_los)
        if as_int(r, "sender_id") == sender_id and (receiver_id is None or as_int(r, "receiver_id") == receiver_id)
    ]

    def rmse_against(model: str, key: str) -> float:
        diffs = []
        model_rows = by_model.get(model, {})
        for row in sionna:
            key_tuple = (as_float(row, "time"), as_int(row, "receiver_id"))
            if key_tuple not in model_rows:
                continue
            a = as_float(row, key)
            b = as_float(model_rows[key_tuple], key)
            if math.isfinite(a) and math.isfinite(b):
                diffs.append((a - b) ** 2)
        return math.sqrt(sum(diffs) / len(diffs)) if diffs else math.nan

    distances = [as_float(r, "distance_m") for r in sionna]
    gains = [as_float(r, "path_gain_db") for r in sionna if math.isfinite(as_float(r, "path_gain_db"))]
    receivers = sorted({as_int(r, "receiver_id") for r in sionna})
    rows = [{
        "label": label,
        "sender_id": sender_id,
        "receiver_ids": "all" if receiver_id is None else str(receiver_id),
        "receiver_count": len(receivers),
        "sionna_rows": len(sionna),
        "delivered_rows": sum(as_int(r, "delivered") for r in sionna),
        "distance_min_m": f"{min(distances):.3f}" if distances else "",
        "distance_max_m": f"{max(distances):.3f}" if distances else "",
        "sionna_path_gain_min_db": f"{min(gains):.3f}" if gains else "",
        "sionna_path_gain_max_db": f"{max(gains):.3f}" if gains else "",
        "fspl_path_gain_rmse_db": f"{rmse_against('fspl', 'path_gain_db'):.3f}",
        "rician_path_gain_rmse_db": f"{rmse_against('rician_k6_seeded', 'path_gain_db'):.3f}",
        "rayleigh_path_gain_rmse_db": f"{rmse_against('rayleigh_seeded', 'path_gain_db'):.3f}",
        "topdown_clear_rows": sum(as_int(r, "clear") for r in los_rows),
        "topdown_blocked_rows": sum(1 - as_int(r, "clear") for r in los_rows),
    }]
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    return output


def plot_scene(lanes: list[dict], buildings: list[dict], center: tuple[float, float], radius_m: float, trajectories: Path, output_name: str = "bailey_scene_overview.png") -> Path:
    PLOT_DIR.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(8, 8))
    for building in buildings:
        if dist(building["centroid"], center) > radius_m:
            continue
        pts = [(x - center[0], y - center[1]) for x, y in building["points"]]
        xs = [x for x, _ in pts] + [pts[0][0]]
        ys = [y for _, y in pts] + [pts[0][1]]
        ax.fill(xs, ys, color="#b8b8b8", alpha=0.55, linewidth=0)
    for lane in lanes:
        if min(dist(p, center) for p in lane["points"]) > radius_m:
            continue
        xs = [x - center[0] for x, _ in lane["points"]]
        ys = [y - center[1] for _, y in lane["points"]]
        ax.plot(xs, ys, color="#444444", linewidth=0.8, alpha=0.55)

    traj = read_csv(trajectories)
    palette = ["#3366aa", "#dd7722", "#228855", "#aa3377", "#7a4fa3", "#777722", "#448888", "#aa4433"]
    vehicle_ids = sorted({as_int(r, "vehicle_id") for r in traj})
    for idx, vid in enumerate(vehicle_ids):
        color = palette[idx % len(palette)]
        rows = [r for r in traj if as_int(r, "vehicle_id") == vid]
        ax.plot([as_float(r, "local_x") for r in rows],
                [as_float(r, "local_y") for r in rows],
                color=color, linewidth=2.4, marker="o", markersize=2, label=f"vehicle {vid}")
    ax.set_title("Bailey SUMO/OSM crop converted to Sionna scene")
    ax.set_xlabel("local x from crop center (m)")
    ax.set_ylabel("local y from crop center (m)")
    ax.axis("equal")
    ax.grid(True, alpha=0.25)
    ax.legend()
    out = PLOT_DIR / output_name
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_channel(channel_csv: Path, baseline_csv: Path | None = None, topdown_los_csv: Path | None = None, output_name: str = "bailey_channel_metrics.png") -> Path:
    rows = [r for r in read_csv(channel_csv) if as_int(r, "sender_id") == 0 and as_int(r, "receiver_id") == 1]
    t = [as_float(r, "time") for r in rows]
    dist_m = [as_float(r, "distance_m") for r in rows]
    gain = [as_float(r, "path_gain_db") for r in rows]
    rss = [as_float(r, "rss_dbm") for r in rows]
    delivered = [as_int(r, "delivered") for r in rows]
    baseline_rows = read_csv(baseline_csv) if baseline_csv else []
    los_rows = read_csv(topdown_los_csv) if topdown_los_csv else []
    blocked_t = [as_float(r, "time") for r in los_rows if not as_int(r, "clear")]

    def finite_or_nan(values: list[float]) -> list[float]:
        return [v if math.isfinite(v) else math.nan for v in values]

    def plot_baselines(ax, key: str) -> None:
        styles = {
            "fspl": ("#444444", "--", "FSPL"),
            "rayleigh_seeded": ("#7a4fa3", ":", "Rayleigh seeded"),
            "rician_k6_seeded": ("#cc7722", "-.", "Rician K=6 dB seeded"),
        }
        for model, (color, style, label) in styles.items():
            model_rows = [r for r in baseline_rows if r.get("model") == model]
            if not model_rows:
                continue
            ax.plot(
                [as_float(r, "time") for r in model_rows],
                [as_float(r, key) for r in model_rows],
                color=color,
                linestyle=style,
                linewidth=1.5,
                alpha=0.9,
                label=label,
            )

    missing = [time for time, value in zip(t, gain) if not math.isfinite(value)]
    fig, axes = plt.subplots(4, 1, figsize=(8, 9), sharex=True)
    axes[0].plot(t, dist_m, color="#333333")
    axes[0].set_ylabel("distance (m)")
    axes[1].step(t, delivered, where="mid", color="#333333")
    axes[1].set_yticks([0, 1], ["drop", "deliver"])
    axes[1].set_ylabel("delivery")
    axes[2].plot(t, finite_or_nan(gain), color="#228855", linewidth=2.2, label="Sionna RT")
    plot_baselines(axes[2], "path_gain_db")
    if missing:
        axes[2].scatter(missing, [-100] * len(missing), marker="x", color="#aa3333", label="no path")
    axes[2].set_ylabel("path gain (dB)")
    axes[2].legend()
    axes[3].plot(t, finite_or_nan(rss), color="#228855", linewidth=2.2, label="Sionna RT")
    plot_baselines(axes[3], "rss_dbm")
    if missing:
        axes[3].scatter(missing, [-80] * len(missing), marker="x", color="#aa3333", label="no RSS")
    axes[3].set_ylabel("RSS (dBm)")
    axes[3].set_xlabel("time (s)")
    axes[3].legend()
    for ax in axes:
        if blocked_t:
            for bt in blocked_t:
                ax.axvline(bt, color="#aa3333", alpha=0.06, linewidth=2)
        ax.grid(True, alpha=0.25)
    fig.suptitle("Bailey OSM/SUMO-aligned V2V channel comparison")
    out = PLOT_DIR / output_name
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_broadcast_channel(channel_csv: Path,
                           baseline_csv: Path,
                           topdown_los_csv: Path,
                           output_name: str = "bailey_broadcast_channel_metrics.png",
                           sender_id: int = 0) -> Path:
    rows = [
        r for r in read_csv(channel_csv)
        if as_int(r, "sender_id") == sender_id
    ]
    baseline_rows = [
        r for r in read_csv(baseline_csv)
        if as_int(r, "sender_id") == sender_id and r.get("model") == "fspl"
    ]
    los_rows = [
        r for r in read_csv(topdown_los_csv)
        if as_int(r, "sender_id") == sender_id and not as_int(r, "clear")
    ]
    receiver_ids = sorted({as_int(r, "receiver_id") for r in rows})
    palette = ["#dd7722", "#228855", "#aa3377", "#7a4fa3", "#777722", "#448888", "#aa4433"]

    by_receiver = {
        rid: [r for r in rows if as_int(r, "receiver_id") == rid]
        for rid in receiver_ids
    }
    baseline_by_receiver = {
        rid: [r for r in baseline_rows if as_int(r, "receiver_id") == rid]
        for rid in receiver_ids
    }

    times = sorted({as_float(r, "time") for r in rows})
    delivery_counts = []
    finite_counts = []
    for time_s in times:
        epoch = [r for r in rows if abs(as_float(r, "time") - time_s) < 1e-9]
        delivery_counts.append(sum(as_int(r, "delivered") for r in epoch))
        finite_counts.append(sum(1 for r in epoch if math.isfinite(as_float(r, "path_gain_db"))))

    fig, axes = plt.subplots(4, 1, figsize=(9, 10), sharex=True)
    for idx, rid in enumerate(receiver_ids):
        color = palette[idx % len(palette)]
        rx_rows = by_receiver[rid]
        label = f"0 -> {rid}"
        axes[0].plot([as_float(r, "time") for r in rx_rows],
                     [as_float(r, "distance_m") for r in rx_rows],
                     color=color, linewidth=1.8, label=label)
        axes[2].plot([as_float(r, "time") for r in rx_rows],
                     [as_float(r, "path_gain_db") if math.isfinite(as_float(r, "path_gain_db")) else math.nan for r in rx_rows],
                     color=color, linewidth=2.0, label=label)
        fspl_rows = baseline_by_receiver.get(rid, [])
        if fspl_rows:
            axes[2].plot([as_float(r, "time") for r in fspl_rows],
                         [as_float(r, "path_gain_db") for r in fspl_rows],
                         color=color, linestyle="--", linewidth=1.0, alpha=0.55)
        axes[3].plot([as_float(r, "time") for r in rx_rows],
                     [as_float(r, "rss_dbm") if math.isfinite(as_float(r, "rss_dbm")) else math.nan for r in rx_rows],
                     color=color, linewidth=2.0, label=label)
    axes[1].step(times, delivery_counts, where="mid", color="#333333", label="delivered")
    axes[1].step(times, finite_counts, where="mid", color="#777777", linestyle="--", label="finite RT path")
    axes[1].set_ylim(-0.2, max(1, len(receiver_ids)) + 0.4)
    axes[1].legend()

    blocked_times = sorted({as_float(r, "time") for r in los_rows})
    for ax in axes:
        for time_s in blocked_times:
            ax.axvline(time_s, color="#aa3333", alpha=0.035, linewidth=2)
        ax.grid(True, alpha=0.25)
    axes[0].set_ylabel("distance (m)")
    axes[1].set_ylabel("receivers")
    axes[2].set_ylabel("path gain (dB)")
    axes[3].set_ylabel("RSS (dBm)")
    axes[3].set_xlabel("time (s)")
    axes[0].legend(ncol=2, fontsize=8)
    axes[2].legend(ncol=2, fontsize=8)
    axes[3].legend(ncol=2, fontsize=8)
    fig.suptitle(f"Broadcast channel from vehicle {sender_id} to {len(receiver_ids)} receivers")
    out = PLOT_DIR / output_name
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_topdown_los(lanes: list[dict], buildings: list[dict], center: tuple[float, float], radius_m: float, trajectories: Path, los_csv: Path) -> Path:
    fig, ax = plt.subplots(figsize=(8, 8))
    for building in buildings:
        if dist(building["centroid"], center) > radius_m:
            continue
        pts = [(x - center[0], y - center[1]) for x, y in building["points"]]
        xs = [x for x, _ in pts] + [pts[0][0]]
        ys = [y for _, y in pts] + [pts[0][1]]
        ax.fill(xs, ys, color="#b8b8b8", alpha=0.6, linewidth=0)
    for lane in lanes:
        if min(dist(p, center) for p in lane["points"]) > radius_m:
            continue
        ax.plot([x - center[0] for x, _ in lane["points"]],
                [y - center[1] for _, y in lane["points"]],
                color="#555555", linewidth=0.7, alpha=0.45)

    rows = {as_float(r, "time"): r for r in read_csv(los_csv)}
    traj = read_csv(trajectories)
    by_time: dict[float, dict[int, dict[str, str]]] = {}
    for r in traj:
        by_time.setdefault(as_float(r, "time"), {})[as_int(r, "vehicle_id")] = r
    for i, time_s in enumerate(sorted(rows)):
        epoch = by_time.get(time_s)
        if not epoch or 0 not in epoch or 1 not in epoch:
            continue
        if i % 2:
            continue
        a = epoch[0]
        b = epoch[1]
        color = "#228855" if as_int(rows[time_s], "clear") else "#aa3333"
        ax.plot([as_float(a, "local_x"), as_float(b, "local_x")],
                [as_float(a, "local_y"), as_float(b, "local_y")],
                color=color, linewidth=1.4, alpha=0.75)
    for vid, color in [(0, "#3366aa"), (1, "#dd7722")]:
        vehicle_rows = [r for r in traj if as_int(r, "vehicle_id") == vid]
        ax.plot([as_float(r, "local_x") for r in vehicle_rows],
                [as_float(r, "local_y") for r in vehicle_rows],
                color=color, linewidth=2.2, label=f"vehicle {vid}")
    ax.set_title("Top-down LOS footprint comparison")
    ax.set_xlabel("local x from crop center (m)")
    ax.set_ylabel("local y from crop center (m)")
    ax.axis("equal")
    ax.grid(True, alpha=0.25)
    ax.legend()
    out = PLOT_DIR / "bailey_topdown_los.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_broadcast_topdown(lanes: list[dict],
                           buildings: list[dict],
                           center: tuple[float, float],
                           radius_m: float,
                           trajectories: Path,
                           los_csv: Path,
                           output_name: str = "bailey_broadcast_topdown_los.png") -> Path:
    fig, ax = plt.subplots(figsize=(8, 8))
    for building in buildings:
        if dist(building["centroid"], center) > radius_m:
            continue
        pts = [(x - center[0], y - center[1]) for x, y in building["points"]]
        xs = [x for x, _ in pts] + [pts[0][0]]
        ys = [y for _, y in pts] + [pts[0][1]]
        ax.fill(xs, ys, color="#b8b8b8", alpha=0.55, linewidth=0)
    for lane in lanes:
        if min(dist(p, center) for p in lane["points"]) > radius_m:
            continue
        ax.plot([x - center[0] for x, _ in lane["points"]],
                [y - center[1] for _, y in lane["points"]],
                color="#555555", linewidth=0.7, alpha=0.42)

    traj = read_csv(trajectories)
    by_key = {
        (as_float(r, "time"), as_int(r, "sender_id"), as_int(r, "receiver_id")): r
        for r in read_csv(los_csv)
    }
    by_time: dict[float, dict[int, dict[str, str]]] = {}
    for row in traj:
        by_time.setdefault(as_float(row, "time"), {})[as_int(row, "vehicle_id")] = row
    for idx, time_s in enumerate(sorted(by_time)):
        if idx % 4:
            continue
        epoch = by_time[time_s]
        if 0 not in epoch:
            continue
        tx = epoch[0]
        for rx_id, rx in sorted(epoch.items()):
            if rx_id == 0:
                continue
            los_row = by_key.get((time_s, 0, rx_id))
            color = "#228855" if los_row and as_int(los_row, "clear") else "#aa3333"
            ax.plot([as_float(tx, "local_x"), as_float(rx, "local_x")],
                    [as_float(tx, "local_y"), as_float(rx, "local_y")],
                    color=color, linewidth=1.1, alpha=0.45)

    palette = ["#3366aa", "#dd7722", "#228855", "#aa3377", "#7a4fa3", "#777722", "#448888", "#aa4433"]
    for idx, vid in enumerate(sorted({as_int(r, "vehicle_id") for r in traj})):
        rows = [r for r in traj if as_int(r, "vehicle_id") == vid]
        ax.plot([as_float(r, "local_x") for r in rows],
                [as_float(r, "local_y") for r in rows],
                color=palette[idx % len(palette)],
                linewidth=2.2,
                label=f"vehicle {vid}")
    ax.set_title("Broadcast top-down LOS footprint comparison")
    ax.set_xlabel("local x from crop center (m)")
    ax.set_ylabel("local y from crop center (m)")
    ax.axis("equal")
    ax.grid(True, alpha=0.25)
    ax.legend(ncol=2, fontsize=8)
    out = PLOT_DIR / output_name
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_3d_preview(lanes: list[dict],
                    buildings: list[dict],
                    center: tuple[float, float],
                    radius_m: float,
                    trajectories: Path,
                    output_name: str = "bailey_scene_3d_preview.png") -> Path:
    fig = plt.figure(figsize=(9, 7))
    ax = fig.add_subplot(111, projection="3d")
    selected = [b for b in buildings if dist(b["centroid"], center) <= radius_m and b["area"] >= 8.0]
    selected.sort(key=lambda b: dist(b["centroid"], center))
    for building in selected[:80]:
        pts = [(x - center[0], y - center[1]) for x, y in building["points"]]
        if len(pts) >= 2 and dist(pts[0], pts[-1]) < 1e-6:
            pts = pts[:-1]
        height = 8.0 + min(18.0, math.sqrt(building["area"]) * 0.35)
        top = [(x, y, height) for x, y in pts]
        sides = []
        for p, q in zip(pts, pts[1:] + pts[:1]):
            sides.append([(p[0], p[1], 0.0), (q[0], q[1], 0.0), (q[0], q[1], height), (p[0], p[1], height)])
        ax.add_collection3d(Poly3DCollection([top] + sides, facecolors="#b8b8b8", edgecolors="#777777", linewidths=0.15, alpha=0.75))
    for lane in lanes:
        if min(dist(p, center) for p in lane["points"]) > radius_m:
            continue
        ax.plot([x - center[0] for x, _ in lane["points"]],
                [y - center[1] for _, y in lane["points"]],
                [0.05] * len(lane["points"]),
                color="#333333", linewidth=0.7, alpha=0.5)
    traj = read_csv(trajectories)
    palette = ["#3366aa", "#dd7722", "#228855", "#aa3377", "#7a4fa3", "#777722", "#448888", "#aa4433"]
    vehicle_ids = sorted({as_int(r, "vehicle_id") for r in traj})
    for idx, vid in enumerate(vehicle_ids):
        color = palette[idx % len(palette)]
        rows = [r for r in traj if as_int(r, "vehicle_id") == vid]
        ax.plot([as_float(r, "local_x") for r in rows],
                [as_float(r, "local_y") for r in rows],
                [1.5] * len(rows),
                color=color, linewidth=2.5, marker="o", markersize=2.0, label=f"vehicle {vid}")
    ax.set_title("3D preview of Sionna OSM scene geometry")
    ax.set_xlabel("local x (m)")
    ax.set_ylabel("local y (m)")
    ax.set_zlabel("height (m)")
    ax.set_xlim(-radius_m, radius_m)
    ax.set_ylim(-radius_m, radius_m)
    ax.set_zlim(0, 35)
    ax.view_init(elev=35, azim=-55)
    ax.legend()
    out = PLOT_DIR / output_name
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def write_real_sumo_files(scenario_dir: Path, lane_a: dict, lane_b: dict, center: tuple[float, float], duration_s: float) -> tuple[Path, Path]:
    SUMO_REAL_DIR.mkdir(parents=True, exist_ok=True)
    route = SUMO_REAL_DIR / "bailey_two_vehicle.rou.xml"
    config = SUMO_REAL_DIR / "bailey_two_vehicle.sumocfg"
    fcd = SUMO_REAL_DIR / "bailey_two_vehicle_fcd.xml"
    net_path = scenario_dir / "osm.net.xml.gz"
    if not net_path.exists():
        net_path = scenario_dir / "osm.net.xml"

    def depart_pos(lane: dict) -> float:
        return max(0.0, min(lane["length"] - 5.0, nearest_s(lane["points"], center) - 40.0))

    route.write_text(f"""<routes>
  <vType id="car" accel="2.6" decel="4.5" length="4.5" maxSpeed="8"/>
  <vehicle id="veh0" type="car" depart="0" departSpeed="8" departPos="{depart_pos(lane_a):.3f}">
    <route edges="{html.escape(lane_a['edge_id'])}"/>
  </vehicle>
  <vehicle id="veh1" type="car" depart="0" departSpeed="8" departPos="{depart_pos(lane_b):.3f}">
    <route edges="{html.escape(lane_b['edge_id'])}"/>
  </vehicle>
</routes>
""")
    config.write_text(f"""<configuration>
  <input>
    <net-file value="{relative_to_file(net_path, config)}"/>
    <route-files value="{relative_to_file(route, config)}"/>
  </input>
  <time>
    <begin value="0"/>
    <end value="{duration_s:.3f}"/>
    <step-length value="0.1"/>
  </time>
  <processing>
    <ignore-route-errors value="true"/>
  </processing>
  <report>
    <no-step-log value="true"/>
    <duration-log.disable value="true"/>
  </report>
</configuration>
""")
    run([sumo_binary("sumo"), "-c", display_path(config), "--fcd-output", display_path(fcd)])
    return config, fcd


def parse_real_sumo_fcd(fcd: Path, center: tuple[float, float]) -> Path:
    out = TABLE_DIR / "bailey_real_sumo_trajectories.csv"
    root = ET.parse(fcd).getroot()
    fieldnames = [
        "time", "vehicle_id", "latitude", "longitude", "sim_x", "sim_y", "edge_id", "lane_id",
        "lane_index", "lane_pos", "local_x", "local_y", "speed", "heading", "true_vx", "true_vy",
        "est_x", "est_y", "est_vx", "est_vy", "updated",
    ]
    last: dict[int, tuple[float, float, float]] = {}
    rows = []
    for timestep in root.findall("timestep"):
        time_s = float(timestep.get("time", "0"))
        for vehicle in timestep.findall("vehicle"):
            raw_id = vehicle.get("id", "")
            if raw_id not in {"veh0", "veh1"}:
                continue
            vid = int(raw_id[-1])
            x = float(vehicle.get("x", "nan"))
            y = float(vehicle.get("y", "nan"))
            speed = float(vehicle.get("speed", "0") or 0)
            lane_id = vehicle.get("lane", "")
            lane_pos = vehicle.get("pos", "0")
            if vid in last:
                prev_t, prev_x, prev_y = last[vid]
                dt = max(time_s - prev_t, 1e-9)
                vx = (x - prev_x) / dt
                vy = (y - prev_y) / dt
            else:
                angle_deg = float(vehicle.get("angle", "0") or 0)
                vx = speed * math.sin(math.radians(angle_deg))
                vy = speed * math.cos(math.radians(angle_deg))
            last[vid] = (time_s, x, y)
            rows.append({
                "time": f"{time_s:.2f}",
                "vehicle_id": vid,
                "latitude": 0,
                "longitude": 0,
                "sim_x": f"{x - center[0]:.6f}",
                "sim_y": f"{y - center[1]:.6f}",
                "edge_id": lane_id.rsplit("_", 1)[0] if "_" in lane_id else lane_id,
                "lane_id": lane_id,
                "lane_index": 0,
                "lane_pos": lane_pos,
                "local_x": f"{x - center[0]:.6f}",
                "local_y": f"{y - center[1]:.6f}",
                "speed": f"{speed:.3f}",
                "heading": vehicle.get("angle", "0"),
                "true_vx": f"{vx:.6f}",
                "true_vy": f"{vy:.6f}",
                "est_x": f"{x - center[0]:.6f}",
                "est_y": f"{y - center[1]:.6f}",
                "est_vx": f"{vx:.6f}",
                "est_vy": f"{vy:.6f}",
                "updated": 1,
            })
    rows.sort(key=lambda r: (float(r["time"]), int(r["vehicle_id"])))
    with out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return out


def plot_real_sumo_overview(lanes: list[dict], buildings: list[dict], center: tuple[float, float], radius_m: float, trajectories: Path) -> Path:
    return plot_scene(lanes, buildings, center, radius_m, trajectories, "bailey_real_sumo_overview.png")


def write_report(scene: Path,
                 trajectories: Path,
                 channel: Path,
                 overview: Path,
                 channel_plot: Path,
                 center: tuple[float, float],
                 metadata: Path,
                 baseline: Path,
                 topdown_los: Path,
                 topdown_plot: Path,
                 preview_3d: Path,
                 real_trajectories: Path,
                 real_channel: Path,
                 real_channel_plot: Path,
                 real_overview: Path,
                 summary: Path,
                 real_summary: Path,
                 broadcast_trajectories: Path,
                 broadcast_channel: Path,
                 broadcast_baseline: Path,
                 broadcast_los: Path,
                 broadcast_summary: Path,
                 broadcast_overview: Path,
                 broadcast_channel_plot: Path,
                 broadcast_topdown_plot: Path,
                 broadcast_3d_preview: Path) -> Path:
    rows = [r for r in read_csv(channel) if as_int(r, "sender_id") == 0 and as_int(r, "receiver_id") == 1]
    delivered = sum(as_int(r, "delivered") for r in rows)
    total = len(rows)
    los_rows = read_csv(topdown_los)
    clear = sum(as_int(r, "clear") for r in los_rows)
    real_rows = [r for r in read_csv(real_channel) if as_int(r, "sender_id") == 0 and as_int(r, "receiver_id") == 1]
    real_delivered = sum(as_int(r, "delivered") for r in real_rows)
    broadcast_rows = [r for r in read_csv(broadcast_channel) if as_int(r, "sender_id") == 0]
    broadcast_delivered = sum(as_int(r, "delivered") for r in broadcast_rows)
    broadcast_receivers = sorted({as_int(r, "receiver_id") for r in broadcast_rows})
    body = f"""<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>Bailey OSM/SUMO Sionna Validation</title>
  <style>
    body {{ font-family: Arial, sans-serif; margin: 28px; color: #222; }}
    figure {{ border: 1px solid #ddd; padding: 10px; background: #fafafa; max-width: 980px; }}
    img {{ max-width: 100%; height: auto; }}
    code {{ background: #f3f3f3; padding: 2px 4px; }}
  </style>
</head>
<body>
  <h1>Bailey OSM/SUMO Sionna Validation</h1>
  <p>This test converts a compact crop of the Bailey SUMO OSM scenario into a Sionna scene with extruded building footprints, then generates V2V channel replay rows for two vehicles moving along SUMO lane shapes.</p>
  <p>Crop center in SUMO coordinates: ({center[0]:.2f}, {center[1]:.2f}). Synthetic lane-shape link 0 -> 1 delivered {delivered} of {total} sampled Sionna rows. The top-down footprint check marked {clear} of {len(los_rows)} sampled LOS segments clear. The real SUMO mini-run delivered {real_delivered} of {len(real_rows)} sampled Sionna rows. The broadcast test delivered {broadcast_delivered} of {len(broadcast_rows)} sender-0 rows across {len(broadcast_receivers)} receivers.</p>
  <ul>
    <li>Scene XML: <code>{html.escape(str(scene.relative_to(REPO_ROOT)))}</code></li>
    <li>Synthetic trajectories: <code>{html.escape(str(trajectories.relative_to(REPO_ROOT)))}</code></li>
    <li>Synthetic Sionna channel CSV: <code>{html.escape(str(channel.relative_to(REPO_ROOT)))}</code></li>
    <li>Baseline channel CSV: <code>{html.escape(str(baseline.relative_to(REPO_ROOT)))}</code></li>
    <li>Top-down LOS CSV: <code>{html.escape(str(topdown_los.relative_to(REPO_ROOT)))}</code></li>
    <li>Synthetic validation summary: <code>{html.escape(str(summary.relative_to(REPO_ROOT)))}</code></li>
    <li>Real SUMO trajectories: <code>{html.escape(str(real_trajectories.relative_to(REPO_ROOT)))}</code></li>
    <li>Real SUMO Sionna channel CSV: <code>{html.escape(str(real_channel.relative_to(REPO_ROOT)))}</code></li>
    <li>Real SUMO validation summary: <code>{html.escape(str(real_summary.relative_to(REPO_ROOT)))}</code></li>
    <li>Broadcast trajectories: <code>{html.escape(str(broadcast_trajectories.relative_to(REPO_ROOT)))}</code></li>
    <li>Broadcast Sionna channel CSV: <code>{html.escape(str(broadcast_channel.relative_to(REPO_ROOT)))}</code></li>
    <li>Broadcast baseline CSV: <code>{html.escape(str(broadcast_baseline.relative_to(REPO_ROOT)))}</code></li>
    <li>Broadcast top-down LOS CSV: <code>{html.escape(str(broadcast_los.relative_to(REPO_ROOT)))}</code></li>
    <li>Broadcast validation summary: <code>{html.escape(str(broadcast_summary.relative_to(REPO_ROOT)))}</code></li>
    <li>Metadata: <code>{html.escape(str(metadata.relative_to(REPO_ROOT)))}</code></li>
  </ul>
  <figure><img src="{html.escape(str(overview.relative_to(ROOT)))}" alt="Bailey scene overview"><figcaption>Road lanes, extruded building footprints, and vehicle paths in the same local SUMO coordinate frame used by Sionna.</figcaption></figure>
  <figure><img src="{html.escape(str(channel_plot.relative_to(ROOT)))}" alt="Bailey channel comparison"><figcaption>Sionna-derived V2V channel overlaid against deterministic FSPL plus seeded Rayleigh and Rician flat-fading baselines. Pale red vertical bands indicate top-down building-footprint LOS intersections.</figcaption></figure>
  <figure><img src="{html.escape(str(topdown_plot.relative_to(ROOT)))}" alt="Top-down LOS comparison"><figcaption>Top-down LOS footprint comparison. Green segments are footprint-clear, red segments intersect at least one selected building footprint.</figcaption></figure>
  <figure><img src="{html.escape(str(preview_3d.relative_to(ROOT)))}" alt="3D scene preview"><figcaption>3D preview of the extruded OSM building meshes, lane centerlines, and vehicle trajectories used by Sionna.</figcaption></figure>
  <figure><img src="{html.escape(str(real_overview.relative_to(ROOT)))}" alt="Real SUMO overview"><figcaption>Vehicle paths parsed from a real headless SUMO mini-run on the Bailey network.</figcaption></figure>
  <figure><img src="{html.escape(str(real_channel_plot.relative_to(ROOT)))}" alt="Real SUMO channel comparison"><figcaption>Sionna channel comparison for the real SUMO FCD-derived vehicle positions.</figcaption></figure>
  <figure><img src="{html.escape(str(broadcast_overview.relative_to(ROOT)))}" alt="Broadcast overview"><figcaption>Multi-vehicle synthetic broadcast scenario with vehicle 0 as the transmitter and all other vehicles as receivers.</figcaption></figure>
  <figure><img src="{html.escape(str(broadcast_channel_plot.relative_to(ROOT)))}" alt="Broadcast channel metrics"><figcaption>Broadcast channel from vehicle 0 to each receiver. Dashed lines on path gain are the receiver-specific FSPL baselines.</figcaption></figure>
  <figure><img src="{html.escape(str(broadcast_topdown_plot.relative_to(ROOT)))}" alt="Broadcast top-down LOS"><figcaption>Top-down footprint checks for sampled broadcast rays from vehicle 0 to every receiver.</figcaption></figure>
  <figure><img src="{html.escape(str(broadcast_3d_preview.relative_to(ROOT)))}" alt="Broadcast 3D preview"><figcaption>3D preview for the multi-vehicle broadcast geometry.</figcaption></figure>
</body>
</html>
"""
    out = ROOT / "index.html"
    out.write_text(body)
    return out


def maybe_download_osm(args: argparse.Namespace) -> Path:
    RUN_DIR.mkdir(parents=True, exist_ok=True)
    dlat = args.height_m / 111_320.0 / 2.0
    dlon = args.width_m / (111_320.0 * math.cos(math.radians(args.lat))) / 2.0
    bbox = f"{args.lon - dlon},{args.lat - dlat},{args.lon + dlon},{args.lat + dlat}"
    osm_get = sumo_tool("osmGet.py")
    osm_build = sumo_tool("osmBuild.py")
    run([sys.executable, str(osm_get), "--bbox", bbox, "--output-dir", str(RUN_DIR), "--prefix", "osm", "--shapes", "--gzip"])
    osm_file = RUN_DIR / "osm_bbox.osm.xml.gz"
    run([sys.executable, str(osm_build), "--osm-file", str(osm_file), "--output-directory", str(RUN_DIR), "--prefix", "osm", "--gzip"])
    return RUN_DIR


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario-dir", type=Path, default=DEFAULT_BAILEY, help="Existing SUMO OSM scenario directory.")
    parser.add_argument("--download-osm", action="store_true", help="Download/build a fresh OSM scenario using SUMO tools.")
    parser.add_argument("--lat", type=float, default=43.0845, help="Center latitude for --download-osm.")
    parser.add_argument("--lon", type=float, default=-77.6743, help="Center longitude for --download-osm.")
    parser.add_argument("--width-m", type=float, default=500.0)
    parser.add_argument("--height-m", type=float, default=500.0)
    parser.add_argument("--center-x", type=float, help="Override SUMO x crop center.")
    parser.add_argument("--center-y", type=float, help="Override SUMO y crop center.")
    parser.add_argument("--radius-m", type=float, default=180.0)
    parser.add_argument("--max-buildings", type=int, default=60)
    parser.add_argument("--duration-s", type=float, default=10.0)
    parser.add_argument("--trajectory-dt-s", type=float, default=0.1)
    parser.add_argument("--channel-interval-ms", type=int, default=250)
    parser.add_argument("--broadcast-vehicle-count", type=int, default=5, help="Vehicles in the synthetic broadcast validation scenario.")
    args = parser.parse_args()

    scenario_dir = maybe_download_osm(args) if args.download_osm else args.scenario_dir
    net_path = scenario_dir / "osm.net.xml.gz"
    poly_path = scenario_dir / "osm.poly.xml.gz"
    if not net_path.exists():
        net_path = scenario_dir / "osm.net.xml"
    if not poly_path.exists():
        poly_path = scenario_dir / "osm.poly.xml"
    if not net_path.exists() or not poly_path.exists():
        raise SystemExit(f"Could not find osm.net.xml(.gz) and osm.poly.xml(.gz) in {scenario_dir}")

    ROOT.mkdir(parents=True, exist_ok=True)
    lanes_root, lanes = load_net(net_path)
    poly_root, buildings = load_buildings(poly_path)
    center_override = (args.center_x, args.center_y) if args.center_x is not None and args.center_y is not None else None
    center = choose_center(lanes, buildings, center_override, args.radius_m)
    lane_a, lane_b = choose_vehicle_lanes(lanes, center, args.radius_m)
    scene = write_scene(buildings, center, args.radius_m, args.max_buildings)
    trajectories = write_trajectories(lane_a, lane_b, center, args.duration_s, args.trajectory_dt_s)
    channel = generate_channel(scene, trajectories, args.channel_interval_ms, args.radius_m)
    baseline = write_baseline_channels(trajectories, args.channel_interval_ms)
    topdown_los = write_topdown_los(trajectories, buildings, center, args.radius_m, args.channel_interval_ms)
    summary = write_validation_summary(
        channel,
        baseline,
        topdown_los,
        TABLE_DIR / "bailey_validation_summary.csv",
        "synthetic_lane_trace",
    )
    metadata = write_metadata(scenario_dir, center, args.radius_m, lane_a, lane_b, scene, trajectories, channel)
    overview = plot_scene(lanes, buildings, center, args.radius_m, trajectories)
    channel_plot = plot_channel(channel, baseline, topdown_los)
    topdown_plot = plot_topdown_los(lanes, buildings, center, args.radius_m, trajectories, topdown_los)
    preview_3d = plot_3d_preview(lanes, buildings, center, args.radius_m, trajectories)

    _, real_fcd = write_real_sumo_files(scenario_dir, lane_a, lane_b, center, min(args.duration_s, 8.0))
    real_trajectories = parse_real_sumo_fcd(real_fcd, center)
    real_channel = generate_channel(
        scene,
        real_trajectories,
        args.channel_interval_ms,
        args.radius_m,
        TABLE_DIR / "bailey_real_sumo_sionna_channel.csv",
    )
    real_baseline = write_baseline_channels(
        real_trajectories,
        args.channel_interval_ms,
        TABLE_DIR / "bailey_real_sumo_baseline_channels.csv",
    )
    real_topdown_los = write_topdown_los(
        real_trajectories,
        buildings,
        center,
        args.radius_m,
        args.channel_interval_ms,
        TABLE_DIR / "bailey_real_sumo_topdown_los.csv",
    )
    real_summary = write_validation_summary(
        real_channel,
        real_baseline,
        real_topdown_los,
        TABLE_DIR / "bailey_real_sumo_validation_summary.csv",
        "real_sumo_fcd_trace",
    )
    real_overview = plot_real_sumo_overview(lanes, buildings, center, args.radius_m, real_trajectories)
    real_channel_plot = plot_channel(
        real_channel,
        real_baseline,
        real_topdown_los,
        "bailey_real_sumo_channel_metrics.png",
    )

    broadcast_lanes = choose_broadcast_lanes(lanes, center, args.radius_m, args.broadcast_vehicle_count)
    broadcast_trajectories = write_broadcast_trajectories(
        broadcast_lanes,
        center,
        args.duration_s,
        args.trajectory_dt_s,
    )
    broadcast_channel = generate_channel(
        scene,
        broadcast_trajectories,
        args.channel_interval_ms,
        args.radius_m * 1.5,
        TABLE_DIR / "bailey_broadcast_sionna_channel.csv",
        sender_id=0,
    )
    broadcast_baseline = write_baseline_channels(
        broadcast_trajectories,
        args.channel_interval_ms,
        TABLE_DIR / "bailey_broadcast_baseline_channels.csv",
        sender_id=0,
    )
    broadcast_los = write_topdown_los(
        broadcast_trajectories,
        buildings,
        center,
        args.radius_m,
        args.channel_interval_ms,
        TABLE_DIR / "bailey_broadcast_topdown_los.csv",
        sender_id=0,
    )
    broadcast_summary = write_validation_summary(
        broadcast_channel,
        broadcast_baseline,
        broadcast_los,
        TABLE_DIR / "bailey_broadcast_validation_summary.csv",
        "synthetic_broadcast_trace",
        sender_id=0,
        receiver_id=None,
    )
    broadcast_overview = plot_scene(
        lanes,
        buildings,
        center,
        args.radius_m,
        broadcast_trajectories,
        "bailey_broadcast_overview.png",
    )
    broadcast_channel_plot = plot_broadcast_channel(
        broadcast_channel,
        broadcast_baseline,
        broadcast_los,
    )
    broadcast_topdown_plot = plot_broadcast_topdown(
        lanes,
        buildings,
        center,
        args.radius_m,
        broadcast_trajectories,
        broadcast_los,
    )
    broadcast_3d_preview = plot_3d_preview(
        lanes,
        buildings,
        center,
        args.radius_m,
        broadcast_trajectories,
        "bailey_broadcast_3d_preview.png",
    )
    report = write_report(
        scene,
        trajectories,
        channel,
        overview,
        channel_plot,
        center,
        metadata,
        baseline,
        topdown_los,
        topdown_plot,
        preview_3d,
        real_trajectories,
        real_channel,
        real_channel_plot,
        real_overview,
        summary,
        real_summary,
        broadcast_trajectories,
        broadcast_channel,
        broadcast_baseline,
        broadcast_los,
        broadcast_summary,
        broadcast_overview,
        broadcast_channel_plot,
        broadcast_topdown_plot,
        broadcast_3d_preview,
    )
    print(f"Wrote report: {report}")


if __name__ == "__main__":
    main()
