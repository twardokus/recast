#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Render SUMO responsiveness artifacts from RECAST result folders.

The tool consumes the behavior-oriented logs emitted by the C++ runner:

  - trajectories.csv
  - control_events.csv
  - metadata.csv

It produces a paper-style map time-lapse and a synchronized safety plot that
make responsive and non-responsive runs visually comparable.
"""

from __future__ import annotations

import argparse
import csv
import gzip
import html
import json
import math
import os
from collections import defaultdict
from pathlib import Path
from typing import Iterable
import xml.etree.ElementTree as ET

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ModuleNotFoundError:
    plt = None
    HAS_MATPLOTLIB = False


COLORS = [
    "#d95f02",  # orange/red: non-responsive
    "#1b9e77",  # green: responsive
    "#7570b3",
    "#e7298a",
]


def display_label(label: str) -> str:
    labels = {
        "replay": "Non-responsive replay",
        "naive-shadow": "Naive responsive shadow",
        "repaired-shadow": "Responsive CTC-KFF shadow",
        "ctc-kff": "CTC-KFF",
    }
    return labels.get(label, label.replace("_", " ").replace("-", " ").title())


def event_label(event_type: str) -> str:
    labels = {
        "scenario_slow_down": "lead brake perturbation",
        "slow_down": "responsive slowdown issued",
        "crossing_slow_down": "crossing yield issued",
        "release_speed_control": "speed control released",
        "release_crossing_speed_control": "crossing yield released",
        "set_speed": "speed command",
        "move_to": "move command",
    }
    return labels.get(event_type, event_type.replace("_", " "))


def event_color(event_type: str, fallback: str) -> str:
    if event_type == "scenario_slow_down":
        return "#222222"
    if event_type in {"release_speed_control", "release_crossing_speed_control"}:
        return "#666666"
    return fallback


def has_crossing_story(events_by_label: dict[str, list[dict]]) -> bool:
    return any(
        str(event.get("type", "")).startswith("crossing") or str(event.get("type", "")).startswith("release_crossing")
        for events in events_by_label.values()
        for event in events
    )


def read_metadata(run_dir: Path) -> dict[str, str]:
    path = run_dir / "metadata.csv"
    if not path.exists():
        return {}
    with path.open(newline="") as f:
        reader = csv.reader(f)
        rows = list(reader)
    if rows and rows[0][:2] == ["parameter", "value"]:
        rows = rows[1:]
    return {row[0]: row[1] if len(row) > 1 else "" for row in rows if row}


def read_csv_dicts(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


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


def load_trajectories(run_dir: Path) -> list[dict[str, float | int]]:
    rows = []
    for row in read_csv_dicts(run_dir / "trajectories.csv"):
        sim_x = parse_float(row.get("sim_x", "nan"))
        sim_y = parse_float(row.get("sim_y", "nan"))
        local_x = parse_float(row.get("local_x", "nan"))
        local_y = parse_float(row.get("local_y", "nan"))
        use_sim = math.isfinite(sim_x) and math.isfinite(sim_y) and (abs(sim_x) > 1e-9 or abs(sim_y) > 1e-9)
        rows.append(
            {
                "time": parse_float(row.get("time", "nan")),
                "vehicle_id": parse_int(row.get("vehicle_id", "-1")),
                "x": sim_x if use_sim else local_x,
                "y": sim_y if use_sim else local_y,
                "edge_id": row.get("edge_id", ""),
                "lane_id": row.get("lane_id", ""),
                "lane_index": parse_int(row.get("lane_index", "-1")),
                "lane_pos": parse_float(row.get("lane_pos", "nan")),
                "local_x": local_x,
                "local_y": local_y,
                "speed": parse_float(row.get("speed", "nan")),
                "heading": parse_float(row.get("heading", "nan")),
                "est_x": parse_float(row.get("est_x", "nan")),
                "est_y": parse_float(row.get("est_y", "nan")),
            }
        )
    return [r for r in rows if r["vehicle_id"] >= 0 and math.isfinite(r["time"]) and math.isfinite(r["x"]) and math.isfinite(r["y"])]


def load_control_events(run_dir: Path) -> list[dict[str, float | int | str | bool]]:
    events = []
    last_kept_by_key = {}
    for row in read_csv_dicts(run_dir / "control_events.csv"):
        event = {
            "time": parse_float(row.get("time", "nan")),
            "vehicle_id": parse_int(row.get("vehicle_id", "-1")),
            "type": row.get("type", ""),
            "successful": row.get("successful", "0") in {"1", "true", "True"},
        }
        key = (event["vehicle_id"], event["type"], event["successful"])
        last_time = last_kept_by_key.get(key)
        if last_time is not None and event["time"] - last_time < 0.5:
            continue
        last_kept_by_key[key] = event["time"]
        events.append(event)
    return events


def load_attack_events(run_dir: Path) -> list[dict[str, float | int | str | bool]]:
    events = []
    for row in read_csv_dicts(run_dir / "attack_events.csv"):
        events.append(
            {
                "time": parse_float(row.get("time", "nan")),
                "type": row.get("type", ""),
                "sender_id": parse_int(row.get("sender_id", "0"), 0),
                "receiver_id": parse_int(row.get("receiver_id", "0"), 0),
                "affected": row.get("affected", "0") in {"1", "true", "True"},
                "detail": row.get("detail", ""),
            }
        )
    return [event for event in events if math.isfinite(event["time"])]


def attack_windows(attack_events_by_label: dict[str, list[dict]]) -> list[tuple[float, float, str]]:
    windows = []
    for label, events in attack_events_by_label.items():
        starts = [event["time"] for event in events if event["type"] == "jam_v2x_start"]
        ends = [event["time"] for event in events if event["type"] == "jam_v2x_end"]
        for start_time in starts:
            end_after = [end_time for end_time in ends if end_time >= start_time]
            if end_after:
                windows.append((start_time, min(end_after), label))
    return windows


def infer_net_path(run_dirs: Iterable[Path], explicit: str | None) -> Path | None:
    if explicit:
        return Path(explicit).expanduser().resolve()

    for run_dir in run_dirs:
        meta = read_metadata(run_dir)
        source = meta.get("source_path", "")
        if not source:
            continue
        sumocfg = Path(source)
        if not sumocfg.is_absolute():
            sumocfg = (Path.cwd() / sumocfg).resolve()
        if not sumocfg.exists():
            continue
        try:
            root = parse_xml(sumocfg)
        except ET.ParseError:
            continue
        for elem in root.iter():
            if elem.tag.endswith("net-file"):
                value = elem.attrib.get("value")
                if value:
                    candidate = (sumocfg.parent / value).resolve()
                    if candidate.exists():
                        return candidate
    return None


def parse_sumo_net(net_path: Path | None) -> list[list[tuple[float, float]]]:
    if not net_path or not net_path.exists():
        return []
    root = parse_xml(net_path)
    polylines = []
    for lane in root.iter("lane"):
        lane_id = lane.attrib.get("id", "")
        if lane_id.startswith(":"):
            continue
        shape = lane.attrib.get("shape")
        if not shape:
            continue
        points = []
        for token in shape.split():
            try:
                x, y = token.split(",")[:2]
                points.append((float(x), float(y)))
            except ValueError:
                continue
        if len(points) >= 2:
            polylines.append(points)
    return polylines


def parse_xml(path: Path) -> ET.Element:
    if path.suffix == ".gz":
        with gzip.open(path, "rb") as f:
            return ET.parse(f).getroot()
    return ET.parse(path).getroot()


def svg_polyline(points, color, width=1.0, opacity=1.0, dash=None):
    if len(points) < 2:
        return ""
    dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
    pts = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    return f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="{width}" stroke-opacity="{opacity}" stroke-linecap="round" stroke-linejoin="round"{dash_attr}/>'


def svg_text(x, y, text, size=12, color="#222222", anchor="start", weight="normal"):
    return (
        f'<text x="{x:.1f}" y="{y:.1f}" font-family="Arial, Helvetica, sans-serif" '
        f'font-size="{size}" font-weight="{weight}" fill="{color}" text-anchor="{anchor}">'
        f"{html.escape(str(text))}</text>"
    )


def svg_callout(x, y, text, color="#222222", dx=10, dy=-16):
    tx = x + dx
    ty = y + dy
    safe = html.escape(str(text))
    width = max(92, min(190, 7 * len(safe) + 14))
    height = 18
    return "\n".join(
        [
            f'<line x1="{x:.1f}" y1="{y:.1f}" x2="{tx:.1f}" y2="{ty + height / 2:.1f}" stroke="{color}" stroke-width="1" opacity="0.85"/>',
            f'<rect x="{tx:.1f}" y="{ty:.1f}" width="{width:.1f}" height="{height}" rx="3" fill="white" stroke="{color}" stroke-width="1" opacity="0.96"/>',
            svg_text(tx + 6, ty + 13, safe, 9, color),
        ]
    )


def make_transform(bbox, width, height, margin=12):
    xmin, xmax, ymin, ymax = bbox
    sx = (width - 2 * margin) / max(xmax - xmin, 1e-9)
    sy = (height - 2 * margin) / max(ymax - ymin, 1e-9)
    scale = min(sx, sy)
    used_w = (xmax - xmin) * scale
    used_h = (ymax - ymin) * scale
    ox = margin + (width - 2 * margin - used_w) / 2
    oy = margin + (height - 2 * margin - used_h) / 2

    def tx(x, y):
        return ox + (x - xmin) * scale, oy + used_h - (y - ymin) * scale

    return tx


def discover_runs(results_root: Path, modes: list[str]) -> list[tuple[str, Path]]:
    candidates: dict[str, tuple[float, Path]] = {}
    for path in results_root.iterdir() if results_root.exists() else []:
        if not path.is_dir() or not (path / "trajectories.csv").exists():
            continue
        meta = read_metadata(path)
        mode = meta.get("framework_mode") or meta.get("run_name") or path.name
        if modes and mode not in modes:
            continue
        mtime = path.stat().st_mtime
        if mode not in candidates or mtime > candidates[mode][0]:
            candidates[mode] = (mtime, path)
    ordered = modes if modes else sorted(candidates)
    return [(mode, candidates[mode][1]) for mode in ordered if mode in candidates]


def parse_run_specs(specs: list[str]) -> list[tuple[str, Path]]:
    runs = []
    for spec in specs:
        if "=" in spec:
            label, path = spec.split("=", 1)
        else:
            path = spec
            label = Path(path).name
        runs.append((label, Path(path).expanduser().resolve()))
    return runs


def group_by_vehicle(rows: list[dict]) -> dict[int, list[dict]]:
    grouped = defaultdict(list)
    for row in rows:
        grouped[row["vehicle_id"]].append(row)
    for vehicle_rows in grouped.values():
        vehicle_rows.sort(key=lambda r: r["time"])
    return dict(grouped)


def nearest_row(rows: list[dict], t: float) -> dict | None:
    if not rows:
        return None
    best = min(rows, key=lambda r: abs(r["time"] - t))
    return best if abs(best["time"] - t) <= 0.151 else None


def choose_vehicle(run_data: list[dict], events_by_label: dict[str, list[dict]], explicit: int | None) -> int:
    if explicit is not None:
        return explicit

    for events in events_by_label.values():
        for event in events:
            if event["successful"] and event["type"] in {"slow_down", "set_speed"}:
                return int(event["vehicle_id"])

    peak = find_divergence_peak(run_data)
    if peak:
        return peak["vehicle_id"]

    common_ids = common_vehicle_ids(run_data)
    if not common_ids:
        raise SystemExit("No common vehicle IDs found across runs.")
    return min(common_ids)


def choose_window(run_data: list[dict], events_by_label: dict[str, list[dict]], start: float | None, end: float | None) -> tuple[float, float]:
    data_min = max(min(r["time"] for r in data["rows"]) for data in run_data)
    data_max = min(max(r["time"] for r in data["rows"]) for data in run_data)

    def clamp_window(candidate_start: float, candidate_end: float) -> tuple[float, float]:
        s = max(data_min, candidate_start)
        e = min(data_max, candidate_end)
        if e <= s:
            span = min(8.0, max(0.0, data_max - data_min))
            center = min(max((candidate_start + candidate_end) / 2.0, data_min), data_max)
            s = max(data_min, center - span / 2.0)
            e = min(data_max, center + span / 2.0)
        return s, e

    if start is not None and end is not None:
        return clamp_window(start, end)

    event_times = [
        event["time"]
        for events in events_by_label.values()
        for event in events
        if event["successful"] and math.isfinite(event["time"]) and event["type"] in {"slow_down", "set_speed", "release_speed_control"}
    ]
    if event_times:
        center = min(event_times)
        return clamp_window(start if start is not None else center - 2.0,
                            end if end is not None else center + 6.0)

    peak = find_divergence_peak(run_data)
    if peak and peak["distance"] > 0.25:
        center = peak["time"]
        return clamp_window(start if start is not None else center - 4.0,
                            end if end is not None else center + 4.0)

    return clamp_window(start if start is not None else data_min,
                        end if end is not None else data_max)


def common_vehicle_ids(run_data: list[dict]) -> set[int]:
    common_ids = None
    for data in run_data:
        ids = set(group_by_vehicle(data["rows"]))
        common_ids = ids if common_ids is None else common_ids & ids
    return common_ids or set()


def find_divergence_peak(run_data: list[dict]) -> dict | None:
    if len(run_data) < 2:
        return None

    grouped = [group_by_vehicle(data["rows"]) for data in run_data[:2]]
    common_ids = set(grouped[0]) & set(grouped[1])
    best = None
    for vid in common_ids:
        times = sorted({round(r["time"], 3) for r in grouped[0][vid]} & {round(r["time"], 3) for r in grouped[1][vid]})
        if not times:
            continue
        sample_step = max(1, len(times) // 500)
        for t in times[::sample_step]:
            a = nearest_row(grouped[0][vid], t)
            b = nearest_row(grouped[1][vid], t)
            if not a or not b:
                continue
            distance = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
            speed_delta = abs((a["speed"] or 0.0) - (b["speed"] or 0.0))
            score = distance + 2.0 * speed_delta
            if best is None or score > best["score"]:
                best = {
                    "vehicle_id": vid,
                    "time": t,
                    "distance": distance,
                    "speed_delta": speed_delta,
                    "score": score,
                }
    return best


def compute_gap_series(rows: list[dict], ego_id: int, start: float, end: float, prefer_same_lane: bool = True) -> tuple[list[float], list[float], int | None, str]:
    by_time = defaultdict(list)
    for row in rows:
        if start <= row["time"] <= end:
            by_time[round(row["time"], 3)].append(row)

    times = []
    distances = []
    closest_vehicle = None
    closest_distance = math.inf
    metric_name = "nearest-vehicle distance"
    for t in sorted(by_time):
        ego = next((r for r in by_time[t] if r["vehicle_id"] == ego_id), None)
        if not ego:
            continue
        best = math.inf
        best_id = None
        has_lane = prefer_same_lane and bool(ego.get("lane_id")) and math.isfinite(ego.get("lane_pos", math.nan))
        if has_lane:
            metric_name = "same-lane lead gap"
            for other in by_time[t]:
                if other["vehicle_id"] == ego_id or other.get("lane_id") != ego.get("lane_id"):
                    continue
                other_pos = other.get("lane_pos", math.nan)
                if not math.isfinite(other_pos):
                    continue
                gap = other_pos - ego["lane_pos"]
                if 0.0 < gap < best:
                    best = gap
                    best_id = other["vehicle_id"]
        else:
            for other in by_time[t]:
                if other["vehicle_id"] == ego_id:
                    continue
                d = math.hypot(ego["x"] - other["x"], ego["y"] - other["y"])
                if d < best:
                    best = d
                    best_id = other["vehicle_id"]
        if math.isfinite(best):
            times.append(t)
            distances.append(best)
            if best < closest_distance:
                closest_distance = best
                closest_vehicle = best_id
    return times, distances, closest_vehicle, metric_name


def infer_lead_id(run_data: list[dict], events_by_label: dict[str, list[dict]], ego_id: int, start: float, end: float) -> int | None:
    for events in events_by_label.values():
        for event in events:
            if event["type"] == "scenario_slow_down" and event["successful"] and start <= event["time"] <= end:
                return int(event["vehicle_id"])

    for data in run_data:
        _, _, closest, _ = compute_gap_series(data["rows"], ego_id, start, end)
        if closest is not None:
            return closest
    return None


def collect_important_events(run_data: list[dict],
                             events_by_label: dict[str, list[dict]],
                             ego_id: int,
                             lead_id: int | None,
                             start: float,
                             end: float) -> list[dict]:
    events_out = []
    seen = set()
    conflict_role = "crossing vehicle" if has_crossing_story(events_by_label) else "lead vehicle"
    for data in run_data:
        for event in events_by_label.get(data["label"], []):
            if not (event["successful"] and start <= event["time"] <= end and event["vehicle_id"] in {ego_id, lead_id}):
                continue
            key = (round(event["time"], 3), event["vehicle_id"], event["type"])
            if key in seen:
                continue
            seen.add(key)
            if lead_id is not None and event["vehicle_id"] == lead_id:
                role = conflict_role
            elif event["vehicle_id"] == ego_id:
                run_role = display_label(data["label"]).lower()
                role = f"{run_role} vehicle" if "responsive" in run_role else f"{run_role} responsive vehicle"
            else:
                role = "vehicle"
            events_out.append(
                {
                    "time": round(event["time"], 3),
                    "vehicleId": int(event["vehicle_id"]),
                    "type": event["type"],
                    "label": event_label(event["type"]),
                    "color": event_color(event["type"], data["color"]),
                    "role": role,
                }
            )
    return events_out


def collect_replay_log_events(control_events: list[dict],
                              attack_windows_list: list[dict]) -> list[dict]:
    log_events = []
    for event in control_events:
        log_events.append({
            "time": event["time"],
            "label": event["label"],
            "detail": event.get("role", "vehicle"),
            "color": event["color"],
            "kind": "control",
        })
    for window in attack_windows_list:
        log_events.append({
            "time": window["start"],
            "label": "V2X jamming starts",
            "detail": window["label"],
            "color": "#9b1c1c",
            "kind": "attack",
        })
        log_events.append({
            "time": window["end"],
            "label": "V2X jamming ends",
            "detail": window["label"],
            "color": "#9b1c1c",
            "kind": "attack",
        })
    return sorted(log_events, key=lambda e: (e["time"], e["label"], e["detail"]))


def run_gap_summary(rows: list[dict], ego_id: int, start: float, end: float, prefer_same_lane: bool = True) -> dict | None:
    times, distances, closest, metric_name = compute_gap_series(rows, ego_id, start, end, prefer_same_lane)
    if not times:
        return None
    min_idx = min(range(len(distances)), key=lambda i: distances[i])
    return {
        "time": round(times[min_idx], 3),
        "distance": round(distances[min_idx], 3),
        "closestVehicleId": int(closest) if closest is not None else None,
        "metric": metric_name,
    }


def build_evidence_payload(run_data: list[dict],
                           events_by_label: dict[str, list[dict]],
                           attack_events_by_label: dict[str, list[dict]],
                           ego_id: int,
                           start: float,
                           end: float) -> dict:
    prefer_same_lane = not has_crossing_story(events_by_label)
    runs = []
    for data in run_data:
        dist_t, dist_y, _, metric_name = compute_gap_series(data["rows"], ego_id, start, end, prefer_same_lane)
        grouped = group_by_vehicle([r for r in data["rows"] if start <= r["time"] <= end])
        ego_rows = grouped.get(ego_id, [])
        command_times = [
            event["time"] for event in events_by_label.get(data["label"], [])
            if event["vehicle_id"] == ego_id and event["successful"] and start <= event["time"] <= end
        ]
        runs.append({
            "label": data["label"],
            "displayLabel": display_label(data["label"]),
            "color": data["color"],
            "gapMetric": metric_name,
            "gap": [[round(t, 3), round(y, 3)] for t, y in zip(dist_t, dist_y) if math.isfinite(y)],
            "speed": [[round(r["time"], 3), round(r["speed"], 3)] for r in ego_rows if math.isfinite(r["speed"])],
            "commandTimes": [round(t, 3) for t in command_times],
        })

    return {
        "start": round(start, 3),
        "end": round(end, 3),
        "runs": runs,
        "attackWindows": [
            {"start": round(w_start, 3), "end": round(w_end, 3), "label": label}
            for w_start, w_end, label in attack_windows(attack_events_by_label)
            if w_end >= start and w_start <= end
        ],
    }


def build_causal_payload(run_data: list[dict],
                         events_by_label: dict[str, list[dict]],
                         attack_events_by_label: dict[str, list[dict]],
                         ego_id: int,
                         start: float,
                         end: float) -> dict:
    crossing_story = has_crossing_story(events_by_label)
    nodes = [
        {"id": "channel", "title": "Channel state", "summary": "V2X availability or jamming"},
        {"id": "observation", "title": "Observation", "summary": "Safety input reaches the twin"},
        {"id": "prediction", "title": "Prediction", "summary": "Conflict is forecast from current state"},
        {"id": "decision", "title": "Decision", "summary": "Responsive control is issued or suppressed"},
        {"id": "behavior", "title": "Behavior", "summary": "Vehicle trajectory diverges"},
        {"id": "outcome", "title": "Outcome", "summary": "Minimum separation changes"},
    ]
    edges = [["channel", "observation"], ["observation", "prediction"], ["prediction", "decision"], ["decision", "behavior"], ["behavior", "outcome"]]
    events = []

    for attack_start, attack_end, label in attack_windows(attack_events_by_label):
        if attack_end < start or attack_start > end:
            continue
        events.append({
            "time": round(max(start, attack_start), 3),
            "node": "channel",
            "kind": "attack",
            "title": "V2X jamming active",
            "detail": f"{display_label(label)} loses safety-channel observations.",
            "color": "#9b1c1c",
        })
        events.append({
            "time": round(min(end, attack_end), 3),
            "node": "observation",
            "kind": "attack",
            "title": "Observation path restored",
            "detail": f"{display_label(label)} exits the jamming window.",
            "color": "#9b1c1c",
        })

    first_yield_time = None
    for data in run_data:
        label = data["label"]
        for event in events_by_label.get(label, []):
            if not (event["successful"] and event["vehicle_id"] == ego_id and start <= event["time"] <= end):
                continue
            event_type = event["type"]
            if event_type == "crossing_slow_down":
                first_yield_time = event["time"] if first_yield_time is None else min(first_yield_time, event["time"])
                events.extend([
                    {
                        "time": round(event["time"], 3),
                        "node": "observation",
                        "kind": "evidence",
                        "title": "Crossing vehicle observed",
                        "detail": f"{display_label(label)} has enough state to evaluate the intersection conflict.",
                        "color": data["color"],
                    },
                    {
                        "time": round(event["time"], 3),
                        "node": "prediction",
                        "kind": "evidence",
                        "title": "Conflict predicted",
                        "detail": "Short-horizon crossing check predicts the vehicles will arrive too close in space and time.",
                        "color": data["color"],
                    },
                    {
                        "time": round(event["time"], 3),
                        "node": "decision",
                        "kind": "control",
                        "title": event_label(event_type),
                        "detail": f"{display_label(label)} commands the responsive vehicle to yield.",
                        "color": data["color"],
                    },
                ])
            elif event_type == "release_crossing_speed_control":
                events.append({
                    "time": round(event["time"], 3),
                    "node": "behavior",
                    "kind": "control",
                    "title": event_label(event_type),
                    "detail": f"{display_label(label)} releases the yield command after the conflict clears.",
                    "color": event_color(event_type, data["color"]),
                })

    if first_yield_time is not None:
        for attack_start, attack_end, label in attack_windows(attack_events_by_label):
            if attack_start <= first_yield_time <= attack_end:
                jammed_events = events_by_label.get(label, [])
                jammed_has_yield = any(
                    event["type"] == "crossing_slow_down" and event["successful"] and start <= event["time"] <= end
                    for event in jammed_events
                )
                if not jammed_has_yield:
                    events.append({
                        "time": round(first_yield_time, 3),
                        "node": "decision",
                        "kind": "suppressed",
                        "title": "Yield decision suppressed",
                        "detail": f"{display_label(label)} is inside the jamming window, so the causal path from observation to control is broken.",
                        "color": "#9b1c1c",
                    })

    for data in run_data:
        summary = run_gap_summary(data["rows"], ego_id, start, end, prefer_same_lane=not crossing_story)
        if not summary:
            continue
        safer = summary["distance"] >= 25.0
        title = "Separation preserved" if crossing_story and safer else "Close crossing outcome" if crossing_story else "Minimum gap outcome"
        events.append({
            "time": summary["time"],
            "node": "outcome",
            "kind": "outcome",
            "title": title,
            "detail": f"{display_label(data['label'])}: minimum {summary['metric']} is {summary['distance']:.2f} m.",
            "color": data["color"],
        })

    return {
        "nodes": nodes,
        "edges": edges,
        "events": sorted(events, key=lambda e: (e["time"], e["node"], e["title"])),
    }


def trajectory_tail(rows: list[dict], t: float, tail_seconds: float) -> list[dict]:
    return [r for r in rows if t - tail_seconds <= r["time"] <= t]


def draw_roads(ax, roads: list[list[tuple[float, float]]], bbox: tuple[float, float, float, float]):
    xmin, xmax, ymin, ymax = bbox
    for line in roads:
        if not line_overlaps_bbox(line, bbox):
            continue
        xs, ys = zip(*line)
        ax.plot(xs, ys, color="#d0d0d0", linewidth=0.7, zorder=0)


def line_overlaps_bbox(line: list[tuple[float, float]], bbox: tuple[float, float, float, float]) -> bool:
    xmin, xmax, ymin, ymax = bbox
    xs = [p[0] for p in line]
    ys = [p[1] for p in line]
    return max(xs) >= xmin and min(xs) <= xmax and max(ys) >= ymin and min(ys) <= ymax


def make_bbox(run_data: list[dict], ego_id: int, lead_id: int | None, start: float, end: float) -> tuple[float, float, float, float]:
    xs = []
    ys = []
    keep_ids = {ego_id}
    if lead_id is not None:
        keep_ids.add(lead_id)
    for data in run_data:
        for row in data["rows"]:
            if row["vehicle_id"] in keep_ids and start <= row["time"] <= end:
                xs.append(row["x"])
                ys.append(row["y"])
    if not xs:
        for data in run_data:
            for row in data["rows"]:
                if start <= row["time"] <= end:
                    xs.append(row["x"])
                    ys.append(row["y"])
    pad = max(40.0, 0.15 * max(max(xs) - min(xs), max(ys) - min(ys), 1.0))
    return min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad


def render_timelapse(run_data, events_by_label, attack_events_by_label, roads, ego_id, lead_id, start, end, panels, tail_seconds, output_path):
    if not HAS_MATPLOTLIB:
        return render_timelapse_svg(run_data, events_by_label, attack_events_by_label, roads, ego_id, lead_id, start, end, panels, tail_seconds, output_path.with_suffix(".svg"))

    cols = min(3, panels)
    rows_n = math.ceil(panels / cols)
    fig, axes = plt.subplots(rows_n, cols, figsize=(4.6 * cols, 4.2 * rows_n), squeeze=False)
    times = [start + (end - start) * i / max(1, panels - 1) for i in range(panels)]
    grouped = {data["label"]: group_by_vehicle(data["rows"]) for data in run_data}
    bbox = make_bbox(run_data, ego_id, lead_id, start, end)
    windows = attack_windows(attack_events_by_label)
    conflict_label = "crossing vehicle" if has_crossing_story(events_by_label) else "lead vehicle"

    for idx, t in enumerate(times):
        ax = axes[idx // cols][idx % cols]
        if any(w_start <= t <= w_end for w_start, w_end, _ in windows):
            ax.set_facecolor("#fff0f0")
            ax.text(0.02, 0.96, "V2X jamming active", transform=ax.transAxes,
                    va="top", ha="left", fontsize=8, color="#9b1c1c", weight="bold")
        draw_roads(ax, roads, bbox)
        base_rows_at_t = [nearest_row(rows, t) for rows in grouped[run_data[0]["label"]].values()]
        for row in base_rows_at_t:
            if row and row["vehicle_id"] not in {ego_id, lead_id}:
                ax.scatter(row["x"], row["y"], s=7, color="#bdbdbd", alpha=0.35, zorder=1)

        if lead_id is not None:
            lead_rows = grouped[run_data[0]["label"]].get(lead_id, [])
            lead = nearest_row(lead_rows, t)
            if lead:
                tail = trajectory_tail(lead_rows, t, tail_seconds)
                ax.plot([r["x"] for r in tail], [r["y"] for r in tail], color="#222222", linewidth=2.0, alpha=0.65)
                ax.scatter(lead["x"], lead["y"], s=42, color="#222222", label=conflict_label, zorder=4)

        for data_idx, data in enumerate(run_data):
            label = data["label"]
            color = data["color"]
            ego_rows = grouped[label].get(ego_id, [])
            current = nearest_row(ego_rows, t)
            tail = trajectory_tail(ego_rows, t, tail_seconds)
            if tail:
                ax.plot([r["x"] for r in tail], [r["y"] for r in tail], color=color, linewidth=2.6, alpha=0.9, label=label)
            if current:
                ax.scatter(current["x"], current["y"], s=54, color=color, edgecolor="white", linewidth=0.8, zorder=5)

            for event in events_by_label.get(label, []):
                if abs(event["time"] - t) <= 0.25 and event["vehicle_id"] == ego_id:
                    ax.annotate(
                        event["type"].replace("_", " "),
                        xy=(current["x"], current["y"]) if current else (0, 0),
                        xytext=(6, 8 + 12 * data_idx),
                        textcoords="offset points",
                        color=color,
                        fontsize=8,
                    )

        ax.set_title(f"t = {t:.1f}s")
        ax.set_xlim(bbox[0], bbox[1])
        ax.set_ylim(bbox[2], bbox[3])
        ax.set_aspect("equal", adjustable="box")
        ax.set_xticks([])
        ax.set_yticks([])

    for idx in range(panels, rows_n * cols):
        axes[idx // cols][idx % cols].axis("off")

    handles, labels = axes[0][0].get_legend_handles_labels()
    seen = set()
    unique = [(h, l) for h, l in zip(handles, labels) if not (l in seen or seen.add(l))]
    if unique:
        fig.legend([h for h, _ in unique], [l for _, l in unique], loc="lower center", ncol=min(4, len(unique)))
    fig.suptitle(f"Map time-lapse overlay: {conflict_label} and responsive vehicles", y=0.995)
    fig.tight_layout(rect=[0, 0.045, 1, 0.965])
    fig.savefig(output_path, dpi=220)
    plt.close(fig)


def render_timelapse_svg(run_data, events_by_label, attack_events_by_label, roads, ego_id, lead_id, start, end, panels, tail_seconds, output_path):
    cols = min(3, panels)
    rows_n = math.ceil(panels / cols)
    panel_w = 360
    panel_h = 315
    title_h = 34
    legend_h = 38
    width = cols * panel_w
    height = title_h + rows_n * panel_h + legend_h
    times = [start + (end - start) * i / max(1, panels - 1) for i in range(panels)]
    panel_event_window = (end - start) / max(1, panels - 1) * 0.55
    windows = attack_windows(attack_events_by_label)
    conflict_label = "crossing vehicle" if has_crossing_story(events_by_label) else "lead vehicle"
    conflict_legend = "Crossing vehicle" if conflict_label == "crossing vehicle" else "Lead vehicle: externally braked"
    grouped = {data["label"]: group_by_vehicle(data["rows"]) for data in run_data}
    bbox = make_bbox(run_data, ego_id, lead_id, start, end)
    tx = make_transform(bbox, panel_w, panel_h - 34)

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        svg_text(width / 2, 22, f"Map time-lapse overlay: {conflict_label} and responsive vehicles", 16, "#222", "middle", "bold"),
    ]

    for idx, t in enumerate(times):
        col = idx % cols
        row = idx // cols
        x0 = col * panel_w
        y0 = title_h + row * panel_h
        parts.append(f'<g transform="translate({x0},{y0})">')
        parts.append(f'<rect x="8" y="24" width="{panel_w - 16}" height="{panel_h - 42}" fill="#fbfbfb" stroke="#dddddd"/>')
        parts.append(svg_text(panel_w / 2, 16, f"t = {t:.1f}s", 13, "#222", "middle", "bold"))
        if any(w_start <= t <= w_end for w_start, w_end, _ in windows):
            parts.append(f'<rect x="8" y="24" width="{panel_w - 16}" height="{panel_h - 42}" fill="#ffe8e8" opacity="0.42"/>')
            parts.append(svg_text(14, 38, "jamming active", 10, "#9b1c1c", "start", "bold"))

        parts.append('<g transform="translate(0,24)">')
        for line in roads:
            if not line_overlaps_bbox(line, bbox):
                continue
            parts.append(svg_polyline([tx(x, y) for x, y in line], "#b8b8b8", 0.9, 1.0))

        base_rows_at_t = [nearest_row(rows, t) for rows in grouped[run_data[0]["label"]].values()]
        for vehicle_row in base_rows_at_t:
            if vehicle_row and vehicle_row["vehicle_id"] not in {ego_id, lead_id}:
                cx, cy = tx(vehicle_row["x"], vehicle_row["y"])
                parts.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="2.0" fill="#a8a8a8" opacity="0.35"/>')

        if lead_id is not None:
            lead_rows = grouped[run_data[0]["label"]].get(lead_id, [])
            lead = nearest_row(lead_rows, t)
            if lead:
                tail = trajectory_tail(lead_rows, t, tail_seconds)
                parts.append(svg_polyline([tx(r["x"], r["y"]) for r in tail], "#222222", 2.0, 0.70))
                cx, cy = tx(lead["x"], lead["y"])
                parts.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="6.2" fill="#222222" stroke="white" stroke-width="1.2"/>')
                parts.append(svg_text(cx + 8, cy + 4, conflict_label, 9, "#222222"))

                for events in events_by_label.values():
                    for event in events:
                        if event["vehicle_id"] == lead_id and abs(event["time"] - t) <= panel_event_window:
                            parts.append(svg_callout(cx, cy, event_label(event["type"]), "#222222", 12, -34))
                            break

        for data_idx, data in enumerate(run_data):
            label = data["label"]
            color = data["color"]
            ego_rows = grouped[label].get(ego_id, [])
            current = nearest_row(ego_rows, t)
            tail = trajectory_tail(ego_rows, t, tail_seconds)
            if tail:
                parts.append(svg_polyline([tx(r["x"], r["y"]) for r in tail], color, 3.0, 0.92))
            if current:
                cx, cy = tx(current["x"], current["y"])
                parts.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="5.8" fill="{color}" stroke="white" stroke-width="1.2"/>')
                if data_idx == 0:
                    parts.append(svg_text(cx + 8, cy + 4, f"{display_label(label).lower()} vehicle", 9, color))
                for event in events_by_label.get(label, []):
                    if abs(event["time"] - t) <= panel_event_window and event["vehicle_id"] == ego_id:
                        parts.append(svg_callout(cx, cy, event_label(event["type"]), event_color(event["type"], color), 10, -18 - 22 * data_idx))
        parts.append("</g>")
        parts.append("</g>")

    legend_y = height - 18
    legend_x = 18
    windows = attack_windows(attack_events_by_label)

    for data in run_data:
        parts.append(f'<line x1="{legend_x}" y1="{legend_y}" x2="{legend_x + 26}" y2="{legend_y}" stroke="{data["color"]}" stroke-width="4" stroke-linecap="round"/>')
        parts.append(svg_text(legend_x + 34, legend_y + 4, display_label(data["label"]), 12))
        legend_x += 230
    if lead_id is not None:
        parts.append(f'<circle cx="{legend_x + 8}" cy="{legend_y}" r="5" fill="#222"/>')
        parts.append(svg_text(legend_x + 22, legend_y + 4, conflict_legend, 12))

    parts.append("</svg>")
    output_path.write_text("\n".join(parts))
    return output_path


def render_safety_plot(run_data, events_by_label, attack_events_by_label, ego_id, start, end, output_path, lead_id=None):
    if not HAS_MATPLOTLIB:
        return render_safety_plot_svg(run_data, events_by_label, attack_events_by_label, ego_id, start, end, output_path.with_suffix(".svg"), lead_id)

    fig, axes = plt.subplots(2, 1, figsize=(9.5, 6.2), sharex=True)
    lead_candidates = []
    windows = attack_windows(attack_events_by_label)
    crossing_story = has_crossing_story(events_by_label)
    prefer_same_lane = not crossing_story

    for data in run_data:
        rows = [r for r in data["rows"] if start <= r["time"] <= end]
        grouped = group_by_vehicle(rows)
        ego_rows = grouped.get(ego_id, [])
        axes[1].plot([r["time"] for r in ego_rows], [r["speed"] for r in ego_rows], color=data["color"], label=data["label"], linewidth=2.0)

        dist_t, dist_y, closest, metric_name = compute_gap_series(data["rows"], ego_id, start, end, prefer_same_lane)
        if closest is not None:
            lead_candidates.append(closest)
        axes[0].plot(dist_t, dist_y, color=data["color"], label=data["label"], linewidth=2.0)

        for event in events_by_label.get(data["label"], []):
            if event["vehicle_id"] == ego_id and start <= event["time"] <= end and event["successful"]:
                for ax in axes:
                    ax.axvline(event["time"], color=data["color"], linestyle="--", alpha=0.35, linewidth=1.0)
                axes[1].annotate(event_label(event["type"]), xy=(event["time"], 0), xytext=(4, 10), textcoords="offset points", color=data["color"], fontsize=8)
            if lead_id is not None and event["vehicle_id"] == lead_id and start <= event["time"] <= end and event["successful"]:
                for ax in axes:
                    ax.axvline(event["time"], color="#222222", linestyle="-.", alpha=0.45, linewidth=1.0)
                axes[0].annotate(event_label(event["type"]), xy=(event["time"], 0), xytext=(4, 12), textcoords="offset points", color="#222222", fontsize=8)

    for attack_start, attack_end, _ in windows:
        if attack_end < start or attack_start > end:
            continue
        for ax in axes:
            ax.axvspan(max(start, attack_start), min(end, attack_end), color="#ffd6d6", alpha=0.42)
        axes[0].annotate("V2X jamming window", xy=(max(start, attack_start), 0), xytext=(4, 18),
                         textcoords="offset points", color="#9b1c1c", fontsize=8)

    axes[0].axhline(40.0, color="#444444", linestyle=":", linewidth=1.0, label="40 m intervention search gap")
    axes[0].set_ylabel(f"{metric_name.capitalize()} (m)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="best")

    axes[1].set_ylabel("Responsive vehicle speed (m/s)")
    axes[1].set_xlabel("Simulation time (s)")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(loc="best")

    if lead_id is not None:
        fig.suptitle("Crossing response: responsive vehicle yields to crossing vehicle" if crossing_story else "Lane-aware response: responsive vehicle reacts to lead vehicle")
    else:
        fig.suptitle("Safety response traces")
    fig.tight_layout()
    fig.savefig(output_path, dpi=220)
    plt.close(fig)

    return lead_candidates[0] if lead_candidates else None


def svg_plot_polyline(points, x_min, x_max, y_min, y_max, x0, y0, w, h, color, width=2.0, opacity=1.0):
    if len(points) < 2:
        return ""

    def transform(x, y):
        px = x0 + (x - x_min) / max(x_max - x_min, 1e-9) * w
        py = y0 + h - (y - y_min) / max(y_max - y_min, 1e-9) * h
        return px, py

    return svg_polyline([transform(x, y) for x, y in points], color, width, opacity)


def render_safety_plot_svg(run_data, events_by_label, attack_events_by_label, ego_id, start, end, output_path, lead_id=None):
    width = 920
    height = 590
    chart_x = 76
    chart_w = 790
    chart_h = 205
    chart1_y = 58
    chart2_y = 330
    distance_series = []
    speed_series = []
    lead_candidates = []
    windows = attack_windows(attack_events_by_label)
    crossing_story = has_crossing_story(events_by_label)
    prefer_same_lane = not crossing_story
    plot_title = "Safety response traces"
    if lead_id is not None:
        plot_title = "Crossing response: responsive vehicle yields to crossing vehicle" if crossing_story else "Lane-aware response: responsive vehicle reacts to lead vehicle"

    for data in run_data:
        grouped = group_by_vehicle([r for r in data["rows"] if start <= r["time"] <= end])
        ego_rows = grouped.get(ego_id, [])
        speed_series.append((data, [(r["time"], r["speed"]) for r in ego_rows if math.isfinite(r["speed"])]))
        dist_t, dist_y, closest, metric_name = compute_gap_series(data["rows"], ego_id, start, end, prefer_same_lane)
        if closest is not None:
            lead_candidates.append(closest)
        distance_series.append((data, list(zip(dist_t, dist_y))))

    all_dist = [y for _, series in distance_series for _, y in series]
    all_speed = [y for _, series in speed_series for _, y in series]
    dist_max = max([35.0] + all_dist)
    speed_max = max([1.0] + all_speed)

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        svg_text(width / 2, 24, plot_title, 17, "#222", "middle", "bold"),
    ]

    def draw_axes(y0, title, ylabel, y_max):
        parts.append(f'<rect x="{chart_x}" y="{y0}" width="{chart_w}" height="{chart_h}" fill="#fbfbfb" stroke="#dddddd"/>')
        for frac in [0.25, 0.5, 0.75]:
            yy = y0 + chart_h * frac
            parts.append(f'<line x1="{chart_x}" x2="{chart_x + chart_w}" y1="{yy:.1f}" y2="{yy:.1f}" stroke="#e6e6e6"/>')
        parts.append(svg_text(chart_x + chart_w / 2, y0 - 10, title, 13, "#222", "middle", "bold"))
        parts.append(svg_text(16, y0 + chart_h / 2, ylabel, 12, "#222"))
        parts.append(svg_text(chart_x - 8, y0 + 4, f"{y_max:.0f}", 10, "#444", "end"))
        parts.append(svg_text(chart_x - 8, y0 + chart_h, "0", 10, "#444", "end"))

    draw_axes(chart1_y, metric_name.capitalize(), "gap (m)", dist_max)
    draw_axes(chart2_y, "Responsive vehicle speed", "speed (m/s)", speed_max)

    for attack_start, attack_end, _ in windows:
        x1 = chart_x + (max(start, attack_start) - start) / max(end - start, 1e-9) * chart_w
        x2 = chart_x + (min(end, attack_end) - start) / max(end - start, 1e-9) * chart_w
        if x2 <= chart_x or x1 >= chart_x + chart_w:
            continue
        x1 = max(chart_x, x1)
        x2 = min(chart_x + chart_w, x2)
        for y0 in [chart1_y, chart2_y]:
            parts.append(f'<rect x="{x1:.1f}" y="{y0}" width="{x2 - x1:.1f}" height="{chart_h}" fill="#ffe8e8" opacity="0.55"/>')
        parts.append(svg_text(x1 + 5, chart1_y + chart_h - 8, "V2X jamming window", 10, "#9b1c1c"))

    threshold_y = chart1_y + chart_h - 40.0 / max(dist_max, 1e-9) * chart_h
    parts.append(f'<line x1="{chart_x}" x2="{chart_x + chart_w}" y1="{threshold_y:.1f}" y2="{threshold_y:.1f}" stroke="#444" stroke-dasharray="4,4"/>')
    parts.append(svg_text(chart_x + chart_w - 4, threshold_y - 4, "40 m TTC search gap", 10, "#444", "end"))

    for data, series in distance_series:
        parts.append(svg_plot_polyline(series, start, end, 0.0, dist_max, chart_x, chart1_y, chart_w, chart_h, data["color"], 2.4))
    for data, series in speed_series:
        parts.append(svg_plot_polyline(series, start, end, 0.0, speed_max, chart_x, chart2_y, chart_w, chart_h, data["color"], 2.4))

    plotted_event_labels = set()
    for data in run_data:
        for event in events_by_label.get(data["label"], []):
            if not (start <= event["time"] <= end and event["successful"]):
                continue
            is_follower_event = event["vehicle_id"] == ego_id
            is_lead_event = lead_id is not None and event["vehicle_id"] == lead_id
            if not (is_follower_event or is_lead_event):
                continue

            color = event_color(event["type"], data["color"])
            x = chart_x + (event["time"] - start) / max(end - start, 1e-9) * chart_w
            dash = "5,4" if is_follower_event else "8,3,2,3"
            for y0 in [chart1_y, chart2_y]:
                parts.append(f'<line x1="{x:.1f}" x2="{x:.1f}" y1="{y0}" y2="{y0 + chart_h}" stroke="{color}" stroke-dasharray="{dash}" opacity="0.55"/>')

            label_key = (round(event["time"], 2), event["vehicle_id"], event["type"])
            if label_key not in plotted_event_labels:
                plotted_event_labels.add(label_key)
                y_label = chart1_y + 18 if is_lead_event else chart2_y + 18
                parts.append(svg_text(x + 5, y_label, event_label(event["type"]), 10, color))

    parts.append(svg_text(chart_x, height - 30, f"{start:.1f}s", 11, "#444"))
    parts.append(svg_text(chart_x + chart_w, height - 30, f"{end:.1f}s", 11, "#444", "end"))
    parts.append(svg_text(chart_x + chart_w / 2, height - 12, "simulation time (s)", 12, "#222", "middle"))

    legend_x = chart_x
    legend_y = height - 54
    for data in run_data:
        parts.append(f'<line x1="{legend_x}" y1="{legend_y}" x2="{legend_x + 28}" y2="{legend_y}" stroke="{data["color"]}" stroke-width="4" stroke-linecap="round"/>')
        parts.append(svg_text(legend_x + 36, legend_y + 4, display_label(data["label"]), 12))
        legend_x += 230

    parts.append("</svg>")
    output_path.write_text("\n".join(parts))
    return lead_candidates[0] if lead_candidates else None


def render_replay_html(run_data, events_by_label, attack_events_by_label, roads, ego_id, lead_id, start, end, output_path):
    width = 980
    height = 700
    canvas_w = 940
    canvas_h = 560
    bbox = make_bbox(run_data, ego_id, lead_id, start, end)
    tx = make_transform(bbox, canvas_w, canvas_h, 18)

    times = sorted({
        round(row["time"], 3)
        for data in run_data
        for row in data["rows"]
        if start <= row["time"] <= end
    })
    if len(times) > 350:
        step = math.ceil(len(times) / 350)
        times = times[::step]

    grouped = {data["label"]: group_by_vehicle(data["rows"]) for data in run_data}
    frames = []
    for t in times:
        frame = {"t": t, "runs": []}
        for data in run_data:
            vehicles = []
            for vid, rows in grouped[data["label"]].items():
                row = nearest_row(rows, t)
                if not row:
                    continue
                x, y = tx(row["x"], row["y"])
                vehicles.append({
                    "id": vid,
                    "x": round(x, 2),
                    "y": round(y, 2),
                    "speed": round(row["speed"], 2) if math.isfinite(row["speed"]) else None,
                    "ego": vid == ego_id,
                    "lead": lead_id is not None and vid == lead_id,
                })
            frame["runs"].append({"label": data["label"], "color": data["color"], "vehicles": vehicles})
        frames.append(frame)

    road_lines = []
    for line in roads:
        if not any(bbox[0] <= x <= bbox[1] and bbox[2] <= y <= bbox[3] for x, y in line):
            continue
        road_lines.append([[round(px, 2), round(py, 2)] for px, py in (tx(x, y) for x, y in line)])

    important_events = collect_important_events(run_data, events_by_label, ego_id, lead_id, start, end)
    attack_windows_payload = [
        {"start": round(w_start, 3), "end": round(w_end, 3), "label": label}
        for w_start, w_end, label in attack_windows(attack_events_by_label)
        if w_end >= start and w_start <= end
    ]
    crossing_story = has_crossing_story(events_by_label)
    conflict_label = "crossing vehicle" if crossing_story else "lead vehicle"
    conflict_legend = "Crossing vehicle" if crossing_story else "Lead vehicle: externally braked"
    story_title = (
        "Intersection crossing replay: responsive vehicle yields to crossing vehicle"
        if crossing_story
        else "Responsiveness replay: lead-vehicle brake and responsive-vehicle behavior"
    )

    payload = {
        "width": canvas_w,
        "height": canvas_h,
        "egoId": ego_id,
        "leadId": lead_id,
        "conflictLabel": conflict_label,
        "conflictLegend": conflict_legend,
        "storyTitle": story_title,
        "roads": road_lines,
        "frames": frames,
        "runs": [{"label": data["label"], "displayLabel": display_label(data["label"]), "color": data["color"]} for data in run_data],
        "events": important_events,
        "attackWindows": attack_windows_payload,
        "eventLog": collect_replay_log_events(important_events, attack_windows_payload),
        "causal": build_causal_payload(run_data, events_by_label, attack_events_by_label, ego_id, start, end),
        "evidence": build_evidence_payload(run_data, events_by_label, attack_events_by_label, ego_id, start, end),
    }

    doc = f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>RECAST Responsiveness Replay</title>
  <style>
    body {{ margin: 0; font-family: Arial, Helvetica, sans-serif; background: #f7f7f7; color: #222; }}
    main {{ max-width: {width + 520}px; margin: 24px auto; background: white; padding: 18px 20px 22px; box-shadow: 0 2px 12px rgba(0,0,0,0.10); }}
    h1 {{ font-size: 18px; margin: 0 0 12px; }}
    canvas {{ width: 100%; height: auto; border: 1px solid #ddd; background: #fbfbfb; display: block; }}
    .replay-layout {{ display: grid; grid-template-columns: minmax(0, 1fr) auto; gap: 16px; align-items: start; }}
    .scene-panel {{ min-width: 0; }}
    .controls {{ display: grid; grid-template-columns: auto 1fr auto; gap: 12px; align-items: center; margin-top: 12px; }}
    button {{ font: inherit; padding: 6px 12px; }}
    input[type=range] {{ width: 100%; }}
    .legend {{ display: flex; flex-wrap: wrap; gap: 10px 18px; align-items: center; margin-top: 10px; font-size: 13px; }}
    .swatch {{ display: inline-block; width: 26px; height: 4px; border-radius: 99px; margin-right: 6px; vertical-align: middle; }}
    .event-sidebar {{ border: 1px solid #ddd; background: #fbfbfb; width: 320px; min-width: 240px; max-width: min(560px, 42vw); height: {canvas_h}px; min-height: 240px; max-height: 82vh; overflow: auto; resize: both; display: flex; flex-direction: column; }}
    .event-header {{ padding: 10px 12px; border-bottom: 1px solid #ddd; background: #f2f2f2; }}
    .event-header h2 {{ font-size: 14px; margin: 0 0 3px; }}
    .event-header p {{ font-size: 12px; color: #555; margin: 0; }}
    .event-list {{ overflow: auto; padding: 8px; min-height: 0; }}
    .event-row {{ display: grid; grid-template-columns: 54px 1fr; gap: 8px; padding: 8px; border-left: 4px solid #aaa; background: white; margin-bottom: 8px; opacity: 0.48; }}
    .event-row.past {{ opacity: 0.82; }}
    .event-row.active {{ opacity: 1; outline: 2px solid #222; background: #fffbe8; }}
    .event-time {{ font-weight: bold; font-size: 12px; color: #333; }}
    .event-title {{ font-size: 13px; font-weight: bold; margin-bottom: 2px; }}
    .event-detail {{ font-size: 12px; color: #555; }}
    .empty-events {{ padding: 12px; color: #555; font-size: 13px; }}
    .causal-section {{ margin-top: 16px; display: grid; grid-template-columns: minmax(0, 1.08fr) minmax(320px, 0.92fr); gap: 16px; align-items: stretch; }}
    .causal-panel, .evidence-panel {{ border: 1px solid #ddd; background: #fbfbfb; min-width: 0; }}
    .panel-header {{ padding: 10px 12px; border-bottom: 1px solid #ddd; background: #f2f2f2; }}
    .panel-header h2 {{ font-size: 14px; margin: 0 0 3px; }}
    .panel-header p {{ font-size: 12px; color: #555; margin: 0; }}
    .causal-chain {{ padding: 10px 12px 4px; display: grid; grid-template-columns: repeat(6, minmax(92px, 1fr)); gap: 8px; overflow-x: auto; }}
    .causal-node {{ position: relative; border: 1px solid #d1d1d1; background: white; padding: 9px 8px; min-height: 74px; opacity: 0.48; }}
    .causal-node::after {{ content: ""; position: absolute; top: 50%; right: -9px; width: 9px; border-top: 2px solid #c9c9c9; }}
    .causal-node:last-child::after {{ display: none; }}
    .causal-node.active {{ opacity: 1; border-color: #222; box-shadow: inset 0 0 0 2px rgba(0,0,0,0.08); }}
    .causal-node.attack {{ border-color: #9b1c1c; background: #fff2f2; }}
    .causal-node.control {{ border-color: #1b9e77; background: #f0fbf7; }}
    .causal-node.suppressed {{ border-color: #9b1c1c; background: #fff2f2; }}
    .node-title {{ font-size: 12px; font-weight: bold; margin-bottom: 4px; }}
    .node-summary {{ font-size: 11px; color: #555; line-height: 1.25; }}
    .causal-detail {{ border-top: 1px solid #e0e0e0; margin: 6px 12px 0; padding: 10px 0 12px; min-height: 68px; }}
    .causal-detail-title {{ font-size: 13px; font-weight: bold; margin-bottom: 4px; }}
    .causal-detail-body {{ font-size: 12px; color: #444; line-height: 1.35; }}
    .causal-event-list {{ max-height: 156px; overflow: auto; border-top: 1px solid #e0e0e0; padding: 8px 12px 10px; }}
    .causal-event {{ display: grid; grid-template-columns: 54px 1fr; gap: 8px; font-size: 12px; padding: 6px 0; opacity: 0.45; }}
    .causal-event.active {{ opacity: 1; font-weight: bold; }}
    .causal-event.past {{ opacity: 0.75; }}
    .evidence-canvas {{ width: 100%; height: auto; display: block; background: white; }}
    @media (max-width: 1100px) {{
      .replay-layout {{ grid-template-columns: 1fr; }}
      .event-sidebar {{ width: auto; max-width: none; height: 260px; resize: vertical; }}
      .causal-section {{ grid-template-columns: 1fr; }}
      .causal-chain {{ grid-template-columns: repeat(6, 140px); }}
    }}
  </style>
</head>
<body>
<main>
  <h1>{html.escape(story_title)}</h1>
  <div class="replay-layout">
    <div class="scene-panel">
      <canvas id="scene" width="{canvas_w}" height="{canvas_h}"></canvas>
      <div class="controls">
        <button id="play">Play</button>
        <input id="slider" type="range" min="0" max="0" value="0">
        <span id="time">0.0s</span>
      </div>
      <div class="legend" id="legend"></div>
    </div>
    <aside class="event-sidebar" aria-label="Event log">
      <div class="event-header">
        <h2>Event log</h2>
        <p>Rows become active when the replay reaches each event.</p>
      </div>
      <div class="event-list" id="eventLog"></div>
    </aside>
  </div>
  <section class="causal-section" aria-label="Causal explanation and evidence traces">
    <div class="causal-panel">
      <div class="panel-header">
        <h2>Causal story</h2>
        <p>Derived from attack, control, and trajectory logs; nodes light up as the replay reaches each mechanism.</p>
      </div>
      <div class="causal-chain" id="causalChain"></div>
      <div class="causal-detail" id="causalDetail"></div>
      <div class="causal-event-list" id="causalEventList"></div>
    </div>
    <div class="evidence-panel">
      <div class="panel-header">
        <h2>Evidence traces</h2>
        <p>Minimum separation, responsive speed, jamming windows, and control-command timing.</p>
      </div>
      <canvas id="evidence" class="evidence-canvas" width="680" height="360"></canvas>
    </div>
  </section>
</main>
<script>
const data = {json.dumps(payload)};
const canvas = document.getElementById('scene');
const ctx = canvas.getContext('2d');
const slider = document.getElementById('slider');
const timeLabel = document.getElementById('time');
const playButton = document.getElementById('play');
const legend = document.getElementById('legend');
const eventLog = document.getElementById('eventLog');
const causalChain = document.getElementById('causalChain');
const causalDetail = document.getElementById('causalDetail');
const causalEventList = document.getElementById('causalEventList');
const evidenceCanvas = document.getElementById('evidence');
const evidenceCtx = evidenceCanvas.getContext('2d');
slider.max = Math.max(0, data.frames.length - 1);
legend.innerHTML = data.runs.map(r => `<span><span class="swatch" style="background:${{r.color}}"></span>${{r.displayLabel}}</span>`).join('') +
  ` <span><span class="swatch" style="background:#222"></span>${{data.conflictLegend || 'Conflict vehicle'}}</span>`;
let timer = null;

function runDisplayLabel(label) {{
  const run = data.runs.find(r => r.label === label);
  return run ? run.displayLabel : label;
}}

function renderEventLog() {{
  if (!data.eventLog.length) {{
    eventLog.innerHTML = '<div class="empty-events">No annotated events in this replay window.</div>';
    return;
  }}
  eventLog.innerHTML = data.eventLog.map((event, idx) => `
    <div class="event-row" data-event-index="${{idx}}" style="border-left-color:${{event.color}}">
      <div class="event-time">${{event.time.toFixed(2)}}s</div>
      <div>
        <div class="event-title">${{event.label}}</div>
        <div class="event-detail">${{event.detail}}</div>
      </div>
    </div>
  `).join('');
}}

function renderCausalPanel() {{
  causalChain.innerHTML = data.causal.nodes.map(node => `
    <div class="causal-node" data-node-id="${{node.id}}">
      <div class="node-title">${{node.title}}</div>
      <div class="node-summary">${{node.summary}}</div>
    </div>
  `).join('');
  causalEventList.innerHTML = data.causal.events.map((event, idx) => `
    <div class="causal-event" data-causal-index="${{idx}}" style="border-left:4px solid ${{event.color}}; padding-left:7px;">
      <div>${{event.time.toFixed(2)}}s</div>
      <div>${{event.title}}</div>
    </div>
  `).join('');
}}

function updateCausalPanel(t) {{
  const pastEvents = data.causal.events.filter(event => event.time <= t);
  const current = pastEvents.length ? pastEvents[pastEvents.length - 1] : null;
  const latestByNode = new Map();
  pastEvents.forEach(event => latestByNode.set(event.node, event));
  causalChain.querySelectorAll('.causal-node').forEach(nodeEl => {{
    const nodeEvent = latestByNode.get(nodeEl.dataset.nodeId);
    nodeEl.classList.toggle('active', Boolean(nodeEvent));
    nodeEl.classList.remove('attack', 'control', 'suppressed');
    if (nodeEvent) nodeEl.classList.add(nodeEvent.kind);
  }});
  if (current) {{
    causalDetail.innerHTML = `
      <div class="causal-detail-title" style="color:${{current.color}}">${{current.time.toFixed(2)}}s: ${{current.title}}</div>
      <div class="causal-detail-body">${{current.detail}}</div>
    `;
  }} else {{
    causalDetail.innerHTML = '<div class="causal-detail-title">Waiting for causal evidence</div><div class="causal-detail-body">Advance the replay to see logged mechanisms activate.</div>';
  }}
  const rows = causalEventList.querySelectorAll('.causal-event');
  rows.forEach((row, idx) => {{
    const event = data.causal.events[idx];
    const isPast = event.time <= t;
    const isActive = current && idx === data.causal.events.indexOf(current);
    row.classList.toggle('past', isPast);
    row.classList.toggle('active', isActive);
  }});
}}

function evidenceBounds(seriesKey) {{
  const values = [];
  for (const run of data.evidence.runs) {{
    for (const point of run[seriesKey]) values.push(point[1]);
  }}
  const maxValue = Math.max(1, ...values.filter(v => Number.isFinite(v)));
  return [0, maxValue * 1.08];
}}

function drawEvidence(t) {{
  const ctx2 = evidenceCtx;
  const w = evidenceCanvas.width;
  const h = evidenceCanvas.height;
  ctx2.clearRect(0, 0, w, h);
  ctx2.fillStyle = 'white';
  ctx2.fillRect(0, 0, w, h);
  const margin = {{ left: 52, right: 18, top: 24, bottom: 36 }};
  const plotW = w - margin.left - margin.right;
  const rowH = 126;
  const gapY = 30;
  const speedY = 186;
  const xFor = x => margin.left + (x - data.evidence.start) / Math.max(data.evidence.end - data.evidence.start, 1e-9) * plotW;
  const drawAxis = (y0, title, ymax) => {{
    ctx2.strokeStyle = '#dddddd';
    ctx2.strokeRect(margin.left, y0, plotW, rowH);
    ctx2.fillStyle = '#222';
    ctx2.font = 'bold 12px Arial';
    ctx2.fillText(title, margin.left, y0 - 8);
    ctx2.font = '10px Arial';
    ctx2.fillStyle = '#555';
    ctx2.fillText(ymax.toFixed(0), 8, y0 + 8);
    ctx2.fillText('0', 30, y0 + rowH);
  }};
  const gapMax = evidenceBounds('gap')[1];
  const speedMax = evidenceBounds('speed')[1];
  drawAxis(gapY, 'minimum separation / gap (m)', gapMax);
  drawAxis(speedY, 'responsive vehicle speed (m/s)', speedMax);
  for (const window of data.evidence.attackWindows) {{
    const x1 = Math.max(margin.left, xFor(window.start));
    const x2 = Math.min(margin.left + plotW, xFor(window.end));
    ctx2.fillStyle = 'rgba(255, 214, 214, 0.52)';
    ctx2.fillRect(x1, gapY, x2 - x1, rowH);
    ctx2.fillRect(x1, speedY, x2 - x1, rowH);
  }}
  const drawSeries = (points, y0, ymax, color) => {{
    if (points.length < 2) return;
    ctx2.strokeStyle = color;
    ctx2.lineWidth = 2;
    ctx2.beginPath();
    points.forEach((point, idx) => {{
      const px = xFor(point[0]);
      const py = y0 + rowH - point[1] / Math.max(ymax, 1e-9) * rowH;
      if (idx === 0) ctx2.moveTo(px, py);
      else ctx2.lineTo(px, py);
    }});
    ctx2.stroke();
  }};
  data.evidence.runs.forEach(run => {{
    drawSeries(run.gap, gapY, gapMax, run.color);
    drawSeries(run.speed, speedY, speedMax, run.color);
    for (const commandTime of run.commandTimes) {{
      const x = xFor(commandTime);
      ctx2.strokeStyle = run.color;
      ctx2.setLineDash([4, 3]);
      ctx2.beginPath();
      ctx2.moveTo(x, gapY);
      ctx2.lineTo(x, speedY + rowH);
      ctx2.stroke();
      ctx2.setLineDash([]);
    }}
  }});
  const cursorX = xFor(t);
  ctx2.strokeStyle = '#222';
  ctx2.lineWidth = 1.5;
  ctx2.beginPath();
  ctx2.moveTo(cursorX, gapY - 12);
  ctx2.lineTo(cursorX, speedY + rowH + 8);
  ctx2.stroke();
  ctx2.fillStyle = '#222';
  ctx2.font = '11px Arial';
  ctx2.fillText(`${{t.toFixed(2)}}s`, Math.min(w - 54, cursorX + 5), speedY + rowH + 22);
  let legendX = margin.left;
  data.evidence.runs.forEach(run => {{
    ctx2.strokeStyle = run.color;
    ctx2.lineWidth = 3;
    ctx2.beginPath();
    ctx2.moveTo(legendX, h - 14);
    ctx2.lineTo(legendX + 22, h - 14);
    ctx2.stroke();
    ctx2.fillStyle = '#222';
    ctx2.font = '11px Arial';
    ctx2.fillText(run.displayLabel, legendX + 28, h - 10);
    legendX += 185;
  }});
}}

function updateEventLog(t) {{
  const rows = eventLog.querySelectorAll('.event-row');
  let activeRow = null;
  rows.forEach((row, idx) => {{
    const event = data.eventLog[idx];
    const isPast = event.time <= t;
    const isActive = Math.abs(event.time - t) <= 0.30 ||
      (idx === data.eventLog.length - 1 && isPast) ||
      (isPast && data.eventLog[idx + 1] && data.eventLog[idx + 1].time > t);
    row.classList.toggle('past', isPast);
    row.classList.toggle('active', isActive);
    if (isActive) activeRow = row;
  }});
  if (activeRow) {{
    activeRow.scrollIntoView({{ block: 'nearest' }});
  }}
}}

function drawRoads() {{
  ctx.lineWidth = 1;
  ctx.strokeStyle = '#d0d0d0';
  for (const line of data.roads) {{
    if (line.length < 2) continue;
    ctx.beginPath();
    ctx.moveTo(line[0][0], line[0][1]);
    for (let i = 1; i < line.length; i++) ctx.lineTo(line[i][0], line[i][1]);
    ctx.stroke();
  }}
}}

function boxesOverlap(a, b) {{
  return !(a.x + a.w < b.x || b.x + b.w < a.x || a.y + a.h < b.y || b.y + b.h < a.y);
}}

function placeLabel(text, x, y, color, occupied) {{
  ctx.font = '12px Arial';
  const paddingX = 6;
  const paddingY = 4;
  const textW = ctx.measureText(text).width;
  const w = textW + paddingX * 2;
  const h = 20;
  const candidates = [
    [10, -28], [10, 12], [-w - 10, -28], [-w - 10, 12],
    [10, -52], [-w - 10, -52], [10, 36], [-w - 10, 36],
    [-w / 2, -64], [-w / 2, 44]
  ];
  let box = null;
  for (const [dx, dy] of candidates) {{
    const candidate = {{
      x: Math.max(4, Math.min(data.width - w - 4, x + dx)),
      y: Math.max(4, Math.min(data.height - h - 4, y + dy)),
      w,
      h
    }};
    if (!occupied.some(other => boxesOverlap(candidate, other))) {{
      box = candidate;
      break;
    }}
  }}
  if (!box) {{
    box = {{ x: Math.max(4, Math.min(data.width - w - 4, x + 10)), y: Math.max(4, Math.min(data.height - h - 4, y + 12)), w, h }};
  }}
  occupied.push(box);
  ctx.strokeStyle = color;
  ctx.lineWidth = 1;
  ctx.globalAlpha = 0.75;
  ctx.beginPath();
  ctx.moveTo(x, y);
  ctx.lineTo(box.x + Math.min(box.w - 8, Math.max(8, x - box.x)), box.y + box.h / 2);
  ctx.stroke();
  ctx.globalAlpha = 1;
  ctx.fillStyle = 'rgba(255,255,255,0.94)';
  ctx.fillRect(box.x, box.y, box.w, box.h);
  ctx.strokeStyle = color;
  ctx.strokeRect(box.x, box.y, box.w, box.h);
  ctx.fillStyle = color;
  ctx.fillText(text, box.x + paddingX, box.y + 14);
}}

function draw(index) {{
  const frame = data.frames[index];
  ctx.clearRect(0, 0, data.width, data.height);
  ctx.fillStyle = '#fbfbfb';
  ctx.fillRect(0, 0, data.width, data.height);
  const attackActive = data.attackWindows.some(w => frame.t >= w.start && frame.t <= w.end);
  if (attackActive) {{
    ctx.fillStyle = 'rgba(255, 220, 220, 0.62)';
    ctx.fillRect(0, 0, data.width, data.height);
    ctx.fillStyle = '#9b1c1c';
    ctx.font = 'bold 13px Arial';
    ctx.fillText('V2X jamming active', 18, 24);
  }}
  drawRoads();
  for (const run of frame.runs) {{
    for (const v of run.vehicles) {{
      if (!v.ego && !v.lead) {{
        ctx.globalAlpha = 0.30;
        ctx.fillStyle = '#999';
        ctx.beginPath();
        ctx.arc(v.x, v.y, 2.2, 0, Math.PI * 2);
        ctx.fill();
      }}
    }}
  }}
  ctx.globalAlpha = 1;
  const tailStart = Math.max(0, index - 25);
  for (let runIdx = 0; runIdx < data.runs.length; runIdx++) {{
    const color = data.runs[runIdx].color;
    ctx.strokeStyle = color;
    ctx.lineWidth = 3;
    ctx.globalAlpha = 0.75;
    ctx.beginPath();
    let started = false;
    for (let i = tailStart; i <= index; i++) {{
      const run = data.frames[i].runs[runIdx];
      if (!run) continue;
      const ego = run.vehicles.find(v => v.ego);
      if (!ego) continue;
      if (!started) {{
        ctx.moveTo(ego.x, ego.y);
        started = true;
      }} else {{
        ctx.lineTo(ego.x, ego.y);
      }}
    }}
    if (started) ctx.stroke();
  }}
  ctx.globalAlpha = 1;

	  const labelTargets = [];
	  let leadTarget = null;
	  for (const run of frame.runs) {{
	    for (const v of run.vehicles) {{
	      if (!v.ego && !v.lead) continue;
	      ctx.fillStyle = v.lead ? '#222' : run.color;
      ctx.strokeStyle = 'white';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
	      ctx.arc(v.x, v.y, v.ego ? 6.5 : 5.5, 0, Math.PI * 2);
	      ctx.fill();
	      ctx.stroke();
	      if (v.ego) {{
	        labelTargets.push({{ text: `${{runDisplayLabel(run.label).toLowerCase()}} vehicle`, x: v.x, y: v.y, color: run.color }});
	      }}
	      if (v.lead && !leadTarget) {{
	        leadTarget = {{ text: data.conflictLabel || 'conflict vehicle', x: v.x, y: v.y, color: '#222' }};
	      }}
	    }}
	  }}
	  const occupiedLabels = [];
	  if (leadTarget) placeLabel(leadTarget.text, leadTarget.x, leadTarget.y, leadTarget.color, occupiedLabels);
	  labelTargets.forEach(target => placeLabel(target.text, target.x, target.y, target.color, occupiedLabels));
	  const activeEvents = data.events.filter(e => Math.abs(e.time - frame.t) <= 0.28);
  if (activeEvents.length) {{
    ctx.fillStyle = 'rgba(255,255,255,0.92)';
    ctx.strokeStyle = '#555';
    ctx.lineWidth = 1;
    ctx.fillRect(12, 12, 360, 26 + 20 * activeEvents.length);
    ctx.strokeRect(12, 12, 360, 26 + 20 * activeEvents.length);
    ctx.font = '13px Arial';
    ctx.fillStyle = '#222';
    ctx.fillText('Event annotations', 24, 31);
	    activeEvents.forEach((e, i) => {{
	      ctx.fillStyle = e.color;
	      ctx.fillText(`${{e.time.toFixed(2)}}s: ${{e.label}} (${{e.role}})`, 24, 53 + 20 * i);
	    }});
	  }}
	  timeLabel.textContent = `${{frame.t.toFixed(2)}}s`;
	  updateEventLog(frame.t);
	  updateCausalPanel(frame.t);
	  drawEvidence(frame.t);
	}}

slider.addEventListener('input', () => draw(Number(slider.value)));
playButton.addEventListener('click', () => {{
  if (timer) {{
    clearInterval(timer);
    timer = null;
    playButton.textContent = 'Play';
    return;
  }}
  playButton.textContent = 'Pause';
  timer = setInterval(() => {{
    slider.value = (Number(slider.value) + 1) % data.frames.length;
    draw(Number(slider.value));
  }}, 80);
}});
renderEventLog();
renderCausalPanel();
draw(0);
</script>
</body>
</html>
"""
    output_path.write_text(doc)
    return output_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-root", type=Path, help="Root containing run folders.")
    parser.add_argument("--runs", nargs="*", default=[], help="Explicit runs as label=/path/to/run or /path/to/run.")
    parser.add_argument("--modes", default="replay,repaired-shadow", help="Comma-separated framework modes to discover from --results-root.")
    parser.add_argument("--net", help="SUMO .net.xml path. Inferred from metadata source_path when omitted.")
    parser.add_argument("--output-dir", type=Path, help="Directory for generated artifacts. Defaults to results_root/visualizations.")
    parser.add_argument("--vehicle-id", type=int, help="Highlighted ego/follower vehicle. Auto-selected when omitted.")
    parser.add_argument("--lead-vehicle-id", type=int, help="Lead/conflict vehicle to emphasize on the map.")
    parser.add_argument("--start", type=float, help="Start time in seconds.")
    parser.add_argument("--end", type=float, help="End time in seconds.")
    parser.add_argument("--panels", type=int, default=6, help="Number of time-lapse panels.")
    parser.add_argument("--tail-seconds", type=float, default=1.5, help="Trajectory tail length shown in each panel.")
    args = parser.parse_args()

    if args.runs:
        run_specs = parse_run_specs(args.runs)
    else:
        if not args.results_root:
            raise SystemExit("Provide --results-root or explicit --runs.")
        modes = [m.strip() for m in args.modes.split(",") if m.strip()]
        run_specs = discover_runs(args.results_root.expanduser().resolve(), modes)

    if len(run_specs) < 1:
        raise SystemExit("No runs found with trajectories.csv.")

    run_data = []
    events_by_label = {}
    attack_events_by_label = {}
    for idx, (label, run_dir) in enumerate(run_specs):
        rows = load_trajectories(run_dir)
        if not rows:
            raise SystemExit(f"No trajectory rows found in {run_dir / 'trajectories.csv'}")
        run_data.append({"label": label, "path": run_dir, "rows": rows, "color": COLORS[idx % len(COLORS)]})
        events_by_label[label] = load_control_events(run_dir)
        attack_events_by_label[label] = load_attack_events(run_dir)

    output_dir = args.output_dir
    if output_dir is None:
        base = args.results_root.expanduser().resolve() if args.results_root else run_specs[0][1].parent
        output_dir = base / "visualizations"
    output_dir.mkdir(parents=True, exist_ok=True)

    ego_id = choose_vehicle(run_data, events_by_label, args.vehicle_id)
    start, end = choose_window(run_data, events_by_label, args.start, args.end)
    if end <= start:
        raise SystemExit("--end must be greater than --start")

    net_path = infer_net_path([path for _, path in run_specs], args.net)
    roads = parse_sumo_net(net_path)

    figure_ext = ".png" if HAS_MATPLOTLIB else ".svg"
    lead_id = args.lead_vehicle_id if args.lead_vehicle_id is not None else infer_lead_id(run_data, events_by_label, ego_id, start, end)

    safety_path = output_dir / f"responsiveness_safety_traces{figure_ext}"
    render_safety_plot(run_data, events_by_label, attack_events_by_label, ego_id, start, end, safety_path, lead_id)

    map_path = output_dir / f"responsiveness_timelapse{figure_ext}"
    render_timelapse(run_data, events_by_label, attack_events_by_label, roads, ego_id, lead_id, start, end, args.panels, args.tail_seconds, map_path)

    replay_path = output_dir / "responsiveness_replay.html"
    render_replay_html(run_data, events_by_label, attack_events_by_label, roads, ego_id, lead_id, start, end, replay_path)
    causal_replay_path = output_dir / "responsiveness_causal_replay.html"
    causal_replay_path.write_text(replay_path.read_text())

    print(f"Runs: {', '.join(f'{d['label']}={d['path']}' for d in run_data)}")
    print(f"Network: {net_path if net_path else 'not found; rendered trajectories without road geometry'}")
    print(f"Highlighted vehicle: {ego_id}")
    if lead_id is not None:
        print(f"Lead/conflict vehicle: {lead_id}")
    print(f"Window: {start:.3f}s to {end:.3f}s")
    print(f"Wrote: {map_path}")
    print(f"Wrote: {safety_path}")
    print(f"Wrote: {replay_path}")
    print(f"Wrote: {causal_replay_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
