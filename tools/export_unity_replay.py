#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Export a RECAST result run as a Unity recorded replay.

The Unity project already consumes SimulationFrame JSON objects through its
Simulator. This tool converts a single result directory's trajectories.csv into
that same schema so Unity can replay paper scenarios without a live WebSocket
or SUMO process.
"""

from __future__ import annotations

import argparse
import csv
import gzip
import json
import math
import re
from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree as ET


WGS84_A = 6378137.0
WGS84_E2 = 0.0066943799901413165
UTM_K0 = 0.9996


def parse_float(value: str, default: float = math.nan) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def parse_int(value: str, default: int = -1) -> int:
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return default


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def read_metadata(run_dir: Path) -> dict[str, str]:
    return {row.get("parameter", ""): row.get("value", "") for row in read_csv(run_dir / "metadata.csv")}


def open_text_maybe_gzip(path: Path):
    if path.suffix == ".gz":
        return gzip.open(path, "rt", encoding="utf-8")
    return path.open("r", encoding="utf-8")


def resolve_path(path_text: str, base: Path | None = None) -> Path:
    path = Path(path_text)
    if path.is_absolute():
        return path
    if path.exists():
        return path.resolve()
    if base is not None:
        candidate = base / path
        if candidate.exists():
            return candidate.resolve()
    return ((base or Path.cwd()) / path).resolve()


def sumocfg_net_file(sumocfg: Path) -> Path | None:
    if not sumocfg.exists():
        return None
    root = ET.parse(sumocfg).getroot()
    node = root.find(".//net-file")
    if node is None:
        return None
    value = node.attrib.get("value", "")
    if not value:
        return None
    return resolve_path(value, sumocfg.parent)


def parse_net_location(net_file: Path) -> dict | None:
    if not net_file.exists():
        return None
    with open_text_maybe_gzip(net_file) as f:
        for line in f:
            if "<location" not in line:
                continue
            elem = ET.fromstring(line.strip())
            net_offset = [float(v) for v in elem.attrib.get("netOffset", "0,0").split(",")]
            proj = elem.attrib.get("projParameter", "")
            zone_match = re.search(r"\+zone=(\d+)", proj)
            if not zone_match:
                return None
            southern = "+south" in proj
            return {
                "net_offset_x": net_offset[0],
                "net_offset_y": net_offset[1],
                "utm_zone": int(zone_match.group(1)),
                "northern": not southern,
                "proj": proj,
            }
    return None


def discover_sumo_projection(run_dir: Path) -> dict | None:
    source_path = read_metadata(run_dir).get("source_path", "")
    if not source_path:
        return None
    sumocfg = resolve_path(source_path, run_dir)
    net_file = sumocfg_net_file(sumocfg)
    if net_file is None:
        return None
    return parse_net_location(net_file)


def inverse_utm(easting: float, northing: float, zone: int, northern: bool = True) -> tuple[float, float]:
    x = easting - 500000.0
    y = northing if northern else northing - 10000000.0
    lon0 = math.radians((zone - 1) * 6 - 180 + 3)
    e1 = (1.0 - math.sqrt(1.0 - WGS84_E2)) / (1.0 + math.sqrt(1.0 - WGS84_E2))
    m = y / UTM_K0
    mu = m / (WGS84_A * (1.0 - WGS84_E2 / 4.0 - 3.0 * WGS84_E2**2 / 64.0 - 5.0 * WGS84_E2**3 / 256.0))
    j1 = 3.0 * e1 / 2.0 - 27.0 * e1**3 / 32.0
    j2 = 21.0 * e1**2 / 16.0 - 55.0 * e1**4 / 32.0
    j3 = 151.0 * e1**3 / 96.0
    j4 = 1097.0 * e1**4 / 512.0
    fp = mu + j1 * math.sin(2.0 * mu) + j2 * math.sin(4.0 * mu) + j3 * math.sin(6.0 * mu) + j4 * math.sin(8.0 * mu)
    ep2 = WGS84_E2 / (1.0 - WGS84_E2)
    c1 = ep2 * math.cos(fp) ** 2
    t1 = math.tan(fp) ** 2
    n1 = WGS84_A / math.sqrt(1.0 - WGS84_E2 * math.sin(fp) ** 2)
    r1 = WGS84_A * (1.0 - WGS84_E2) / (1.0 - WGS84_E2 * math.sin(fp) ** 2) ** 1.5
    d = x / (n1 * UTM_K0)
    lat = fp - (n1 * math.tan(fp) / r1) * (
        d**2 / 2.0
        - (5.0 + 3.0 * t1 + 10.0 * c1 - 4.0 * c1**2 - 9.0 * ep2) * d**4 / 24.0
        + (61.0 + 90.0 * t1 + 298.0 * c1 + 45.0 * t1**2 - 252.0 * ep2 - 3.0 * c1**2) * d**6 / 720.0
    )
    lon = lon0 + (
        d
        - (1.0 + 2.0 * t1 + c1) * d**3 / 6.0
        + (5.0 - 2.0 * c1 + 28.0 * t1 - 3.0 * c1**2 + 8.0 * ep2 + 24.0 * t1**2) * d**5 / 120.0
    ) / math.cos(fp)
    return math.degrees(lat), math.degrees(lon)


def load_trajectories(run_dir: Path) -> list[dict]:
    rows = []
    for row in read_csv(run_dir / "trajectories.csv"):
        t = parse_float(row.get("time"))
        vid = parse_int(row.get("vehicle_id"))
        lat = parse_float(row.get("latitude"))
        lon = parse_float(row.get("longitude"))
        if vid < 0 or not all(math.isfinite(v) for v in [t, lat, lon]):
            continue
        rows.append({
            "time": t,
            "vehicle_id": vid,
            "identifier": f"veh{vid}",
            "latitude": lat,
            "longitude": lon,
            "speed": parse_float(row.get("speed"), 0.0),
            "angle": parse_float(row.get("heading"), 0.0),
            "sim_x": parse_float(row.get("sim_x")),
            "sim_y": parse_float(row.get("sim_y")),
            "local_x": parse_float(row.get("local_x")),
            "local_y": parse_float(row.get("local_y")),
        })
    rows.sort(key=lambda r: (r["time"], r["vehicle_id"]))
    return rows


def synthesize_geo_from_local(rows: list[dict]) -> tuple[list[dict], bool]:
    candidates = [
        row for row in rows
        if all(math.isfinite(row.get(k, math.nan)) for k in ["latitude", "longitude", "local_x", "local_y"])
    ]
    if not candidates:
        return rows, False

    origin = min(candidates, key=lambda r: abs(r["local_x"]) + abs(r["local_y"]))
    origin_lat = origin["latitude"]
    origin_lon = origin["longitude"]
    meters_per_deg_lat = 111_320.0
    meters_per_deg_lon = meters_per_deg_lat * math.cos(math.radians(origin_lat))
    if abs(meters_per_deg_lon) < 1e-9:
        return rows, False

    adjusted = []
    for row in rows:
        out = dict(row)
        if math.isfinite(row.get("local_x", math.nan)) and math.isfinite(row.get("local_y", math.nan)):
            out["latitude"] = origin_lat + row["local_y"] / meters_per_deg_lat
            out["longitude"] = origin_lon + row["local_x"] / meters_per_deg_lon
        adjusted.append(out)
    return adjusted, True


def apply_heading_lateral_offset(row: dict, offset_m: float) -> tuple[float, float]:
    sim_x = row.get("sim_x", math.nan)
    sim_y = row.get("sim_y", math.nan)
    if not math.isfinite(sim_x) or not math.isfinite(sim_y) or abs(offset_m) < 1e-9:
        return sim_x, sim_y
    heading = math.radians(row.get("angle", 0.0) if math.isfinite(row.get("angle", math.nan)) else 0.0)
    # SUMO heading 0 points north/+Y. Positive offset moves to the vehicle's right.
    return sim_x + math.cos(heading) * offset_m, sim_y - math.sin(heading) * offset_m


def synthesize_geo_from_sumo_projection(rows: list[dict], projection: dict | None, lateral_offset_m: float = 0.0) -> tuple[list[dict], bool]:
    if not projection:
        return rows, False
    adjusted = []
    for row in rows:
        out = dict(row)
        if math.isfinite(row.get("sim_x", math.nan)) and math.isfinite(row.get("sim_y", math.nan)):
            sim_x, sim_y = apply_heading_lateral_offset(row, lateral_offset_m)
            easting = sim_x - projection["net_offset_x"]
            northing = sim_y - projection["net_offset_y"]
            lat, lon = inverse_utm(easting, northing, projection["utm_zone"], projection["northern"])
            out["latitude"] = lat
            out["longitude"] = lon
        adjusted.append(out)
    return adjusted, True


def load_control_events(run_dir: Path) -> list[dict]:
    events = []
    for row in read_csv(run_dir / "control_events.csv"):
        t = parse_float(row.get("time"))
        vid = parse_int(row.get("vehicle_id"))
        if vid < 0 or not math.isfinite(t):
            continue
        events.append({
            "time": t,
            "vehicle_id": vid,
            "type": row.get("type", ""),
            "successful": row.get("successful", "0") in {"1", "true", "True"},
        })
    return events


def lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def lerp_angle_degrees(a: float, b: float, t: float) -> float:
    delta = ((b - a + 180.0) % 360.0) - 180.0
    return (a + delta * t) % 360.0


def interpolate_row(a: dict, b: dict, t: float) -> dict:
    span = max(b["time"] - a["time"], 1e-9)
    alpha = max(0.0, min(1.0, (t - a["time"]) / span))
    out = {
        "time": t,
        "vehicle_id": a["vehicle_id"],
        "identifier": a["identifier"],
        "latitude": lerp(a["latitude"], b["latitude"], alpha),
        "longitude": lerp(a["longitude"], b["longitude"], alpha),
        "speed": lerp(a["speed"], b["speed"], alpha),
        "angle": lerp_angle_degrees(a["angle"], b["angle"], alpha),
        "sim_x": lerp(a["sim_x"], b["sim_x"], alpha) if math.isfinite(a["sim_x"]) and math.isfinite(b["sim_x"]) else math.nan,
        "sim_y": lerp(a["sim_y"], b["sim_y"], alpha) if math.isfinite(a["sim_y"]) and math.isfinite(b["sim_y"]) else math.nan,
    }
    return out


def resample_trajectories(rows: list[dict], interval_ms: float | None) -> list[dict]:
    if not interval_ms or interval_ms <= 0.0:
        return rows

    grouped: dict[int, list[dict]] = defaultdict(list)
    for row in rows:
        grouped[row["vehicle_id"]].append(row)
    for vehicle_rows in grouped.values():
        vehicle_rows.sort(key=lambda r: r["time"])

    start = min(row["time"] for row in rows)
    end = max(row["time"] for row in rows)
    dt = interval_ms / 1000.0
    times = []
    t = start
    while t < end:
        times.append(round(t, 6))
        t += dt
    times.append(round(end, 6))

    resampled = []
    for vid, vehicle_rows in grouped.items():
        if len(vehicle_rows) == 1:
            resampled.append(vehicle_rows[0])
            continue

        idx = 0
        first_t = vehicle_rows[0]["time"]
        last_t = vehicle_rows[-1]["time"]
        for sample_t in times:
            if sample_t < first_t - 1e-9 or sample_t > last_t + 1e-9:
                continue
            while idx + 1 < len(vehicle_rows) and vehicle_rows[idx + 1]["time"] < sample_t:
                idx += 1
            if idx + 1 >= len(vehicle_rows):
                resampled.append(dict(vehicle_rows[-1], time=sample_t))
            else:
                resampled.append(interpolate_row(vehicle_rows[idx], vehicle_rows[idx + 1], sample_t))

    resampled.sort(key=lambda r: (r["time"], r["vehicle_id"]))
    return resampled


def row_distance(a: dict, b: dict) -> float:
    if all(math.isfinite(v) for v in [a.get("sim_x", math.nan), a.get("sim_y", math.nan), b.get("sim_x", math.nan), b.get("sim_y", math.nan)]):
        return math.hypot(a["sim_x"] - b["sim_x"], a["sim_y"] - b["sim_y"])

    meters_per_deg_lat = 111_320.0
    lat0 = math.radians((a["latitude"] + b["latitude"]) * 0.5)
    meters_per_deg_lon = meters_per_deg_lat * math.cos(lat0)
    return math.hypot(
        (a["longitude"] - b["longitude"]) * meters_per_deg_lon,
        (a["latitude"] - b["latitude"]) * meters_per_deg_lat,
    )


def build_frames(rows: list[dict],
                 control_events: list[dict],
                 run_name: str,
                 ego_id: int | None,
                 conflict_id: int | None,
                 conflict_line_distance: float,
                 max_frames: int | None) -> list[dict]:
    by_time: dict[float, list[dict]] = defaultdict(list)
    for row in rows:
        by_time[round(row["time"], 3)].append(row)

    times = sorted(by_time)
    if max_frames and len(times) > max_frames:
        step = math.ceil(len(times) / max_frames)
        times = times[::step]
    source_start_time = times[0] if times else 0.0
    time_ms_values = [round((t - source_start_time) * 1000) for t in times]

    events_by_ms: dict[int, list[dict]] = defaultdict(list)
    for event in control_events:
        if event["successful"]:
            event_ms = round((event["time"] - source_start_time) * 1000)
            if event_ms >= 0:
                nearest_ms = min(time_ms_values, key=lambda ms: abs(ms - event_ms)) if time_ms_values else event_ms
                events_by_ms[nearest_ms].append(event)

    frames = []
    for t in times:
        vehicles = []
        rows_at_t = sorted(by_time[t], key=lambda r: r["vehicle_id"])
        rows_by_id = {r["vehicle_id"]: r for r in rows_at_t}
        for row in rows_at_t:
            vehicles.append({
                "identifier": row["identifier"],
                "latitude": row["latitude"],
                "longitude": row["longitude"],
                "speed": row["speed"] if math.isfinite(row["speed"]) else 0.0,
                "angle": row["angle"] if math.isfinite(row["angle"]) else 0.0,
            })

        visualizations = []
        if ego_id is not None and conflict_id is not None and ego_id in rows_by_id and conflict_id in rows_by_id:
            distance = row_distance(rows_by_id[ego_id], rows_by_id[conflict_id])
            if distance <= conflict_line_distance:
                visualizations.append({
                    "type": "line",
                    "identifierA": f"veh{ego_id}",
                    "identifierB": f"veh{conflict_id}",
                    "duration": 0.2,
                    "colorR": 1.0,
                    "colorG": 0.24,
                    "colorB": 0.18,
                    "radius": 0.12,
                    "parameters": {"distanceMeters": round(distance, 3)},
                })

        frame_ms = round((t - source_start_time) * 1000)
        for event in events_by_ms.get(frame_ms, []):
            visualizations.append({
                "type": "agent",
                "identifierA": f"veh{event['vehicle_id']}",
                "duration": 1.25,
                "parameters": {
                    "stopFlash": 1.0,
                    "eventType": event["type"],
                },
            })

        frame = {
            "time": f"{frame_ms}ms",
            "count": len(vehicles),
            "vehicles": vehicles,
        }
        if visualizations:
            frame["visualizations"] = visualizations
        frames.append(frame)

    return frames


def local_origin_geo(rows: list[dict]) -> tuple[float, float] | None:
    candidates = [
        row for row in rows
        if all(math.isfinite(row.get(k, math.nan)) for k in ["latitude", "longitude", "local_x", "local_y"])
    ]
    if not candidates:
        return None

    origin = min(candidates, key=lambda r: abs(r["local_x"]) + abs(r["local_y"]))
    return origin["latitude"], origin["longitude"]


def build_map_metadata(rows: list[dict], center_override: tuple[float, float] | None = None) -> dict:
    valid = [
        row for row in rows
        if math.isfinite(row.get("latitude", math.nan)) and math.isfinite(row.get("longitude", math.nan))
    ]
    if not valid:
        return {}

    min_lat = min(row["latitude"] for row in valid)
    max_lat = max(row["latitude"] for row in valid)
    min_lon = min(row["longitude"] for row in valid)
    max_lon = max(row["longitude"] for row in valid)
    if center_override is not None:
        center_lat, center_lon = center_override
    else:
        center_lat = (min_lat + max_lat) * 0.5
        center_lon = (min_lon + max_lon) * 0.5

    meters_per_deg_lat = 111_320.0
    meters_per_deg_lon = meters_per_deg_lat * math.cos(math.radians(center_lat))
    radius_m = 0.0
    for row in valid:
        dx = (row["longitude"] - center_lon) * meters_per_deg_lon
        dy = (row["latitude"] - center_lat) * meters_per_deg_lat
        radius_m = max(radius_m, math.hypot(dx, dy))

    recommended_length_m = max(400, int(math.ceil((radius_m * 2.0 + 160.0) / 400.0) * 400))
    return {
        "centerLatitude": center_lat,
        "centerLongitude": center_lon,
        "minLatitude": min_lat,
        "maxLatitude": max_lat,
        "minLongitude": min_lon,
        "maxLongitude": max_lon,
        "trajectoryRadiusMeters": round(radius_m, 3),
        "recommendedGenerationLengthMeters": recommended_length_m,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True, help="Result run directory containing trajectories.csv.")
    parser.add_argument("--output", type=Path, required=True, help="Unity replay JSON output path.")
    parser.add_argument("--name", help="Replay name stored in the JSON metadata.")
    parser.add_argument("--ego-id", type=int, help="Vehicle to emphasize with optional conflict lines.")
    parser.add_argument("--conflict-id", type=int, help="Conflict vehicle to connect to --ego-id when close.")
    parser.add_argument("--conflict-line-distance", type=float, default=35.0, help="Draw a Unity line when ego/conflict are within this many meters.")
    parser.add_argument("--coordinate-source", choices=["sumo", "local", "logged"], default="sumo", help="Use SUMO net projection from sim_x/sim_y when available, smooth local meter coordinates, or raw logged lat/lon.")
    parser.add_argument("--vehicle-lateral-offset-m", type=float, default=0.0, help="Visualization-only heading-relative offset applied before projection; positive moves each vehicle to its right.")
    parser.add_argument("--resample-interval-ms", type=float, default=16.667, help="Interpolate trajectory rows to this frame interval for smoother Unity playback. Use 0 to preserve logged rows.")
    parser.add_argument("--max-frames", type=int, help="Optionally downsample to at most this many frames.")
    args = parser.parse_args()

    run_dir = args.run_dir.expanduser().resolve()
    rows = load_trajectories(run_dir)
    if not rows:
        raise SystemExit(f"No trajectory rows found in {run_dir / 'trajectories.csv'}")

    synthesized_geo = False
    center_override = None
    if args.coordinate_source == "sumo":
        rows, synthesized_geo = synthesize_geo_from_sumo_projection(rows, discover_sumo_projection(run_dir), args.vehicle_lateral_offset_m)
        if synthesized_geo:
            center_override = local_origin_geo(rows)
    if not synthesized_geo and args.coordinate_source in {"sumo", "local"}:
        rows, synthesized_geo = synthesize_geo_from_local(rows)
        center_override = local_origin_geo(rows)
    rows = resample_trajectories(rows, args.resample_interval_ms)
    control_events = load_control_events(run_dir)
    frames = build_frames(
        rows,
        control_events,
        args.name or run_dir.name,
        args.ego_id,
        args.conflict_id,
        args.conflict_line_distance,
        args.max_frames,
    )

    payload = {
        "schema": "cvdt.unity-replay.v1",
        "name": args.name or run_dir.name,
        "sourceRun": str(run_dir),
        "frameCount": len(frames),
        "sourceStartTimeSeconds": rows[0]["time"],
        "coordinateSource": args.coordinate_source if synthesized_geo else "logged",
        "startTimeMs": frames[0]["time"] if frames else "0ms",
        "map": build_map_metadata(rows, center_override),
        "frames": frames,
    }

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2))
    print(f"Wrote {len(frames)} Unity frames to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
