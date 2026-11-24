#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Mine SUMO intersection-crossing conflicts for responsiveness evaluation.

The script builds two-vehicle crossing scenarios (plus background traffic)
from connected movements in a SUMO network. Vehicle 1 ignores junction
right-of-way, so without V2V the priority vehicle has no warning. It sweeps
departure offsets, screens each candidate with a non-responsive replay run,
then evaluates finalists with responsive and jammed runs.

Selection (--selection):
  screen  (default) Finalists are chosen only from the non-responsive replay:
          candidates whose replay minimum distance is at most
          --max-replay-distance, most severe first. Every finalist is kept
          and reported, whatever the responsive outcome, so the set is not
          biased toward scenarios where V2V helps.
  legacy  The original procedure: keep finalists only if the responsive run
          improves on the replay/jammed runs by --min-responsive-improvement
          and keeps --min-responsive-distance, ranked by a score that also
          rewards visual context. This selects on the outcome being measured.

Each evaluated candidate keeps its scenario directory with a scenario.conf
that the experiment harness (experiments/run_experiments.py) can run.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import os
import gzip
import json
import math
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, asdict
from pathlib import Path
from xml.sax.saxutils import quoteattr


@dataclass
class Movement:
    junction: str
    from_edge: str
    to_edge: str
    route_edges: list[str]
    edge_type: str
    approach_angle: float
    straightness: float
    from_length: float
    route_length: float
    lane_count: int
    speed: float
    junction_degree: int
    nearby_buildings: int
    nearby_pois: int
    junction_x: float
    junction_y: float


@dataclass
class Trial:
    index: int
    movement_a: Movement
    movement_b: Movement
    depart_a: float
    depart_b: float
    background_movements: list[Movement]
    background_trips: list[dict[str, str]]
    sumocfg: str


def parse_shape(value: str) -> list[tuple[float, float]]:
    points = []
    for token in value.split():
        x, y = token.split(",", 1)[:2]
        points.append((float(x), float(y)))
    return points


def parse_xml(path: Path) -> ET.Element:
    if path.suffix == ".gz":
        with gzip.open(path, "rt", encoding="utf-8") as f:
            return ET.parse(f).getroot()
    return ET.parse(path).getroot()


def segment_angle(p0: tuple[float, float], p1: tuple[float, float]) -> float:
    return math.atan2(p1[1] - p0[1], p1[0] - p0[0])


def angle_delta(a: float, b: float) -> float:
    d = abs((a - b + math.pi) % (2 * math.pi) - math.pi)
    return d


def nearby_count(points: list[tuple[float, float]], x: float, y: float, radius: float) -> int:
    r2 = radius * radius
    return sum(1 for px, py in points if (px - x) * (px - x) + (py - y) * (py - y) <= r2)


def polygon_centroid(shape: str) -> tuple[float, float] | None:
    points = parse_shape(shape)
    if not points:
        return None
    return (
        sum(p[0] for p in points) / len(points),
        sum(p[1] for p in points) / len(points),
    )


def find_sumo_aux_file(net_path: Path, stem: str) -> Path | None:
    candidates = [
        net_path.parent / f"{stem}.xml.gz",
        net_path.parent / f"{stem}.xml",
        net_path.parent / f"osm.{stem}.xml.gz",
        net_path.parent / f"osm.{stem}.xml",
    ]
    for candidate in candidates:
        if candidate.exists():
            return candidate
    return None


def load_context_points(net_path: Path) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    poly_path = find_sumo_aux_file(net_path, "poly")
    if poly_path is None:
        return [], []

    root = parse_xml(poly_path)
    buildings = []
    pois = []
    for poly in root.iter("poly"):
        poly_type = poly.attrib.get("type", "")
        centroid = polygon_centroid(poly.attrib.get("shape", ""))
        if centroid is None:
            continue
        if poly_type.startswith("building."):
            buildings.append(centroid)
        elif poly_type.startswith(("amenity.", "shop.", "tourism.")):
            pois.append(centroid)
    for poi in root.iter("poi"):
        poi_type = poi.attrib.get("type", "")
        if not poi_type.startswith(("amenity.", "shop.", "tourism.")):
            continue
        try:
            pois.append((float(poi.attrib["x"]), float(poi.attrib["y"])))
        except (KeyError, ValueError):
            continue
    return buildings, pois


def load_passenger_edge_centers(net_path: Path) -> dict[str, tuple[float, float]]:
    root = parse_xml(net_path)
    centers = {}
    for edge in root.iter("edge"):
        edge_id = edge.attrib.get("id", "")
        if not edge_id or edge_id.startswith(":") or edge.attrib.get("function") == "internal":
            continue
        lanes = list(edge.iter("lane"))
        if not lanes or not any(lane_allows_passenger(lane) for lane in lanes):
            continue
        shape = parse_shape(lanes[0].attrib.get("shape", ""))
        if not shape:
            continue
        centers[edge_id] = (
            sum(p[0] for p in shape) / len(shape),
            sum(p[1] for p in shape) / len(shape),
        )
    return centers


def find_background_trips_file(net_path: Path) -> Path | None:
    candidate = net_path.parent / "osm.passenger.trips.xml"
    return candidate if candidate.exists() else None


def select_background_trips(
    net_path: Path,
    center_x: float,
    center_y: float,
    count: int,
    radius: float,
    first_vehicle_id: int,
) -> list[dict[str, str]]:
    if count <= 0:
        return []
    trips_path = find_background_trips_file(net_path)
    if trips_path is None:
        return []

    edge_centers = load_passenger_edge_centers(net_path)
    root = parse_xml(trips_path)
    candidates = []
    for trip in root.iter("trip"):
        from_edge = trip.attrib.get("from", "")
        to_edge = trip.attrib.get("to", "")
        points = [edge_centers.get(from_edge), edge_centers.get(to_edge)]
        points = [p for p in points if p is not None]
        if not points:
            continue
        distance = min(math.hypot(px - center_x, py - center_y) for px, py in points)
        if distance <= radius:
            candidates.append((distance, dict(trip.attrib)))

    candidates.sort(key=lambda item: item[0])
    selected = []
    for i, (_, attrs) in enumerate(candidates[:count]):
        attrs["id"] = f"veh{first_vehicle_id + i}"
        attrs["type"] = "veh_background"
        attrs["depart"] = f"{1.2 + i * 0.45:.3f}"
        attrs["departLane"] = attrs.get("departLane", "best")
        attrs["departSpeed"] = attrs.get("departSpeed", "max")
        selected.append(attrs)
    return selected


def road_type_score(edge_type: str) -> float:
    if edge_type in {"highway.primary", "highway.secondary"}:
        return 4.0
    if edge_type in {"highway.tertiary", "highway.primary_link", "highway.secondary_link"}:
        return 3.0
    if edge_type in {"highway.residential", "highway.unclassified"}:
        return 2.0
    if edge_type == "highway.service":
        return 0.5
    return 1.0


def lane_allows_passenger(lane: ET.Element) -> bool:
    allow = set(lane.attrib.get("allow", "").split())
    disallow = set(lane.attrib.get("disallow", "").split())
    if "all" in disallow or "passenger" in disallow or "private" in disallow:
        return False
    if allow:
        return "passenger" in allow or "private" in allow or "all" in allow
    return True


def movement_visual_score(movement: Movement) -> float:
    return (
        min(movement.nearby_buildings, 30) * 0.45 +
        min(movement.nearby_pois, 15) * 0.25 +
        min(movement.junction_degree, 8) * 1.5 +
        road_type_score(movement.edge_type) +
        min(movement.lane_count, 4) * 0.75 +
        min(movement.speed / 10.0, 3.0)
    )


def load_movements(net_path: Path, context_radius: float, max_turn_angle_deg: float) -> list[Movement]:
    root = parse_xml(net_path)
    building_points, poi_points = load_context_points(net_path)
    junctions = {
        j.attrib["id"]: (float(j.attrib.get("x", "0")), float(j.attrib.get("y", "0")))
        for j in root.iter("junction")
        if not j.attrib.get("id", "").startswith(":")
    }

    edges: dict[str, dict] = {}
    for edge in root.iter("edge"):
        edge_id = edge.attrib.get("id", "")
        if not edge_id or edge_id.startswith(":") or edge.attrib.get("function") == "internal":
            continue
        lanes = list(edge.iter("lane"))
        if not lanes:
            continue
        passenger_lanes = [lane for lane in lanes if lane_allows_passenger(lane)]
        if not passenger_lanes:
            continue
        shape = parse_shape(lanes[0].attrib.get("shape", ""))
        if len(shape) < 2:
            continue
        edges[edge_id] = {
            "from": edge.attrib.get("from", ""),
            "to": edge.attrib.get("to", ""),
            "type": edge.attrib.get("type", ""),
            "length": float(lanes[0].attrib.get("length", "0")),
            "speed": float(lanes[0].attrib.get("speed", "0")),
            "lane_count": len(passenger_lanes),
            "shape": shape,
        }

    connections = []
    for conn in root.iter("connection"):
        from_edge = conn.attrib.get("from", "")
        to_edge = conn.attrib.get("to", "")
        if from_edge in edges and to_edge in edges:
            connections.append((from_edge, to_edge))
    outgoing_by_edge: dict[str, list[str]] = {}
    for from_edge, to_edge in connections:
        outgoing_by_edge.setdefault(from_edge, []).append(to_edge)

    connected_edges_by_junction: dict[str, set[str]] = {}
    for edge_id, edge in edges.items():
        if edge["from"]:
            connected_edges_by_junction.setdefault(edge["from"], set()).add(edge_id)
        if edge["to"]:
            connected_edges_by_junction.setdefault(edge["to"], set()).add(edge_id)

    movements = []
    seen = set()
    for from_edge, to_edge in connections:
        key = (from_edge, to_edge)
        if key in seen or from_edge not in edges or to_edge not in edges:
            continue
        seen.add(key)

        incoming = edges[from_edge]
        outgoing = edges[to_edge]
        junction = incoming["to"]
        if junction != outgoing["from"] or junction not in junctions:
            continue
        if incoming["length"] < 80 or outgoing["length"] < 35:
            continue

        in_shape = incoming["shape"]
        out_shape = outgoing["shape"]
        approach_angle = segment_angle(in_shape[-2], in_shape[-1])
        exit_angle = segment_angle(out_shape[0], out_shape[1])
        straightness = angle_delta(approach_angle, exit_angle)
        if straightness > math.radians(max_turn_angle_deg):
            continue

        route_edges = [from_edge, to_edge]
        route_length = incoming["length"] + outgoing["length"]
        best_next = None
        best_next_delta = math.inf
        for next_edge in outgoing_by_edge.get(to_edge, []):
            if next_edge == from_edge or next_edge not in edges:
                continue
            next_shape = edges[next_edge]["shape"]
            if len(next_shape) < 2:
                continue
            next_angle = segment_angle(next_shape[0], next_shape[1])
            delta = angle_delta(exit_angle, next_angle)
            if delta < best_next_delta:
                best_next_delta = delta
                best_next = next_edge
        if best_next is not None and best_next_delta <= math.radians(50):
            route_edges.append(best_next)
            route_length += edges[best_next]["length"]
        if route_length < 180:
            continue

        jx, jy = junctions[junction]
        movements.append(
            Movement(
                junction=junction,
                from_edge=from_edge,
                to_edge=to_edge,
                route_edges=route_edges,
                edge_type=incoming["type"],
                approach_angle=approach_angle,
                straightness=straightness,
                from_length=incoming["length"],
                route_length=route_length,
                lane_count=incoming["lane_count"],
                speed=incoming["speed"],
                junction_degree=len(connected_edges_by_junction.get(junction, set())),
                nearby_buildings=nearby_count(building_points, jx, jy, context_radius),
                nearby_pois=nearby_count(poi_points, jx, jy, context_radius),
                junction_x=jx,
                junction_y=jy,
            )
        )
    return movements


def candidate_pairs(
    movements: list[Movement],
    limit: int,
    min_junction_degree: int,
    visual_score_weight: float,
) -> list[tuple[Movement, Movement]]:
    by_junction: dict[str, list[Movement]] = {}
    for movement in movements:
        by_junction.setdefault(movement.junction, []).append(movement)

    pairs = []
    for _, items in by_junction.items():
        if len(items) < 2:
            continue
        for i, a in enumerate(items):
            for b in items[i + 1:]:
                if min(a.junction_degree, b.junction_degree) < min_junction_degree:
                    continue
                if a.from_edge == b.from_edge or a.to_edge == b.to_edge:
                    continue
                crossing = math.degrees(angle_delta(a.approach_angle, b.approach_angle))
                if 60 <= crossing <= 120:
                    visual = (movement_visual_score(a) + movement_visual_score(b)) * 0.5
                    score = (
                        abs(crossing - 90) +
                        math.degrees(a.straightness + b.straightness) * 0.25 -
                        visual_score_weight * visual
                    )
                    pairs.append((score, a, b))
    pairs.sort(key=lambda item: item[0])
    return [(a, b) for _, a, b in pairs[:limit]]


def approach_distance(movement: Movement) -> float:
    return min(70.0, max(20.0, movement.from_length - 5.0))


def select_background_movements(
    movements: list[Movement],
    conflict_a: Movement,
    conflict_b: Movement,
    count: int,
) -> list[Movement]:
    if count <= 0:
        return []

    conflict_edges = set(conflict_a.route_edges) | set(conflict_b.route_edges)
    same_junction = [m for m in movements if m.junction == conflict_a.junction]
    nearby = [
        m for m in movements
        if m.junction != conflict_a.junction and
        math.hypot(m.junction_x - conflict_a.junction_x, m.junction_y - conflict_a.junction_y) <= 500.0
    ]
    candidates = same_junction + nearby
    scored = []
    seen = set()
    for movement in candidates:
        key = (movement.from_edge, movement.to_edge)
        if key in seen:
            continue
        seen.add(key)
        overlap = len(conflict_edges.intersection(movement.route_edges))
        if overlap > 0:
            continue
        distance = math.hypot(movement.junction_x - conflict_a.junction_x, movement.junction_y - conflict_a.junction_y)
        score = movement_visual_score(movement) - distance / 120.0
        scored.append((score, movement))
    scored.sort(key=lambda item: item[0], reverse=True)
    return [movement for _, movement in scored[:count]]


def write_scenario(trial: Trial, net_path: Path, scenario_dir: Path, ignore_prob: float) -> Path:
    scenario_dir.mkdir(parents=True, exist_ok=True)
    route_path = scenario_dir / "routes.rou.xml"
    sumocfg_path = scenario_dir / "scenario.sumocfg"
    route_a = " ".join(trial.movement_a.route_edges)
    route_b = " ".join(trial.movement_b.route_edges)
    depart_pos_a = max(0.0, trial.movement_a.from_length - approach_distance(trial.movement_a))
    depart_pos_b = max(0.0, trial.movement_b.from_length - approach_distance(trial.movement_b))
    # SUMO ignores vehicles listed out of departure order, so collect route
    # definitions and departures separately and write departures sorted.
    route_defs = [
        f'  <route id="cross_a" edges="{route_a}"/>',
        f'  <route id="cross_b" edges="{route_b}"/>',
    ]
    departures = [
        (trial.depart_a,
         f'  <vehicle id="veh0" type="veh_passenger" route="cross_a" depart="{trial.depart_a:.3f}"\n'
         f'           departLane="best" departPos="{depart_pos_a:.2f}" departSpeed="max" color="0,0,0"/>'),
        (trial.depart_b,
         f'  <vehicle id="veh1" type="veh_passenger" route="cross_b" depart="{trial.depart_b:.3f}"\n'
         f'           departLane="best" departPos="{depart_pos_b:.2f}" departSpeed="max" color="0,150,120"/>'),
    ]
    for i, movement in enumerate(trial.background_movements):
        route_id = f"background_{i}"
        vehicle_id = f"veh{i + 2}"
        depart = 1.4 + (i % 6) * 0.6 + (i // 6) * 2.0
        speed = min(14.0, max(7.0, movement.speed * 0.85 if movement.speed > 0 else 10.0))
        color_cycle = [
            "70,130,180",
            "180,120,70",
            "130,130,130",
            "180,70,120",
            "90,150,80",
            "160,160,60",
        ]
        route_defs.append(f'  <route id="{route_id}" edges="{" ".join(movement.route_edges)}"/>')
        departures.append((
            depart,
            f'  <vehicle id="{vehicle_id}" type="veh_background" route="{route_id}" depart="{depart:.3f}"\n'
            f'           departLane="best" departPos="random_free" departSpeed="{speed:.2f}" '
            f'color="{color_cycle[i % len(color_cycle)]}"/>'
        ))
    for attrs in trial.background_trips:
        attr_text = " ".join(f"{key}={quoteattr(value)}" for key, value in sorted(attrs.items()))
        departures.append((float(attrs.get("depart", 0.0)), f"  <trip {attr_text}/>"))
    departures.sort(key=lambda item: item[0])

    route_path.write_text(
        f"""<?xml version="1.0" encoding="UTF-8"?>
<routes>
  <vType id="veh_passenger" vClass="passenger" length="4.5" minGap="0.2"
         accel="3.0" decel="8.0" emergencyDecel="9.0" sigma="0"
         maxSpeed="18.0" speedFactor="1.0"
         jmIgnoreFoeProb="{ignore_prob:.3f}" jmIgnoreJunctionFoeProb="{ignore_prob:.3f}"/>
  <vType id="veh_background" vClass="passenger" length="4.5" minGap="1.0"
         accel="2.6" decel="4.5" emergencyDecel="8.0" sigma="0.1"
         maxSpeed="14.0" speedFactor="0.9"
         jmIgnoreFoeProb="0.000" jmIgnoreJunctionFoeProb="0.000"/>
{chr(10).join(route_defs)}
{chr(10).join(xml for _, xml in departures)}
</routes>
""",
        encoding="utf-8",
    )

    sumocfg_path.write_text(
        f"""<?xml version="1.0" encoding="UTF-8"?>
<sumoConfiguration>
  <input>
    <net-file value="{os.path.relpath(net_path.resolve(), scenario_dir.resolve())}"/>
    <route-files value="{route_path.name}"/>
  </input>
  <time>
    <begin value="0"/>
    <end value="30"/>
  </time>
  <processing>
    <ignore-route-errors value="true"/>
    <collision.action value="warn"/>
    <collision.check-junctions value="true"/>
  </processing>
  <report>
    <verbose value="false"/>
    <no-step-log value="true"/>
  </report>
</sumoConfiguration>
""",
        encoding="utf-8",
    )
    (scenario_dir / "scenario.conf").write_text(
        "# Generated by scripts/mine_intersection_conflict.py\n"
        "duration = 14000\n"
        "scenario_type = sumo\n"
        "scenario_path = scenario.sumocfg\n"
        "unity_enabled = false\n",
        encoding="utf-8",
    )
    return sumocfg_path


EXTRA_APP_ARGS: list[str] = []


def run_app(app: Path, sumocfg: Path, results_root: Path, run_name: str, mode: str,
            duration_ms: int, seed: int, state_log_interval: int, attack: bool = False) -> Path | None:
    cmd = [
        str(app),
        "-t", str(duration_ms),
        "--sumo", "-p", str(sumocfg.resolve()),
        "--seed", str(seed),
        "--framework-mode", mode,
        "--delay-min", "50",
        "--delay-max", "500",
        "--run-name", run_name,
        "--results-root", str(results_root),
        "--trajectory-log-interval", "50",
        "--state-log-interval", str(state_log_interval),
        "--unsafe-vehicle", "1",
        "--channel-log", "none",
        *EXTRA_APP_ARGS,
    ]
    if attack:
        cmd += [
            "--attack-mode", "jam-v2x",
            "--attack-start", "0",
            "--attack-end", str(duration_ms),
            "--attack-drop-rate", "1",
            "--attack-target-vehicle", "1",
            "--attack-seed", str(seed + 4),
        ]
    # Each run gets its own results root so parallel runs cannot be confused.
    run_root = (results_root / run_name).resolve()
    if run_root.exists():
        shutil.rmtree(run_root)
    run_root.mkdir(parents=True)
    cmd[cmd.index("--results-root") + 1] = str(run_root)
    completed = subprocess.run(cmd, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, cwd=run_root)
    (run_root / "run.log").write_text(" ".join(cmd) + "\n\n" + completed.stdout, encoding="utf-8")
    if completed.returncode != 0:
        return None
    dirs = [p for p in run_root.iterdir() if p.is_dir() and (p / "trajectories.csv").exists()]
    return max(dirs, key=lambda p: p.stat().st_mtime) if dirs else None


def load_trajectories(run_dir: Path) -> list[dict]:
    rows = []
    path = run_dir / "trajectories.csv"
    if not path.exists():
        return rows
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            try:
                vid = int(row["vehicle_id"])
                if vid not in {0, 1}:
                    continue
                rows.append({
                    "time": float(row["time"]),
                    "vehicle_id": vid,
                    "x": float(row["sim_x"]),
                    "y": float(row["sim_y"]),
                    "speed": float(row["speed"]),
                    "heading": float(row.get("heading", "nan") or "nan"),
                })
            except (KeyError, ValueError):
                continue
    return rows


def load_control_types(run_dir: Path) -> set[str]:
    path = run_dir / "control_events.csv"
    if not path.exists():
        return set()
    with path.open(newline="") as f:
        return {row.get("type", "") for row in csv.DictReader(f)}


def distance_summary(run_dir: Path) -> dict:
    rows = load_trajectories(run_dir)
    by_time: dict[float, dict[int, dict]] = {}
    for row in rows:
        by_time.setdefault(round(row["time"], 3), {})[row["vehicle_id"]] = row
    best = {"min_distance": math.inf, "time": None, "x": None, "y": None}
    for t, vehicles in by_time.items():
        if 0 not in vehicles or 1 not in vehicles:
            continue
        a = vehicles[0]
        b = vehicles[1]
        # Two stopped vehicles near each other are not a conflict.
        if max(a["speed"], b["speed"]) < 1.0:
            continue
        # Only crossing geometry counts; vehicles side by side in adjacent
        # lanes after their paths merge are not an intersection conflict.
        if math.isfinite(a["heading"]) and math.isfinite(b["heading"]):
            crossing = abs((a["heading"] - b["heading"] + 180.0) % 360.0 - 180.0)
            if crossing < 35.0 or crossing > 145.0:
                continue
        d = math.hypot(a["x"] - b["x"], a["y"] - b["y"])
        if d < best["min_distance"]:
            best = {
                "min_distance": d,
                "time": t,
                "x": (a["x"] + b["x"]) / 2,
                "y": (a["y"] + b["y"]) / 2,
            }
    return best


def export_scenario_set(evaluated: list[dict], net: Path, out_dir: Path, selection: str) -> None:
    """Copy evaluated scenarios to out_dir/C01.. with portable paths and a manifest."""
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True)
    manifest = []
    for rank, item in enumerate(evaluated, start=1):
        trial = item["trial"]
        source = Path(trial.sumocfg).parent
        target = out_dir / f"C{rank:02d}"
        target.mkdir()
        shutil.copyfile(source / "routes.rou.xml", target / "routes.rou.xml")
        shutil.copyfile(source / "scenario.conf", target / "scenario.conf")
        config = (source / "scenario.sumocfg").read_text(encoding="utf-8")
        old_net = os.path.relpath(net.resolve(), source.resolve())
        new_net = os.path.relpath(net.resolve(), target.resolve())
        (target / "scenario.sumocfg").write_text(
            config.replace(f'value="{old_net}"', f'value="{new_net}"'), encoding="utf-8")
        manifest.append({
            "scenario": target.name,
            "candidate": trial.index,
            "junction": trial.movement_a.junction,
            "movement_a": " ".join(trial.movement_a.route_edges),
            "movement_b": " ".join(trial.movement_b.route_edges),
            "depart_a": f"{trial.depart_a:.3f}",
            "depart_b": f"{trial.depart_b:.3f}",
            "background_vehicles": len(trial.background_movements) + len(trial.background_trips),
            "selection": selection,
            "screen_replay_min_distance_m": f"{item['replay']['min_distance']:.3f}",
            "screen_responsive_min_distance_m": f"{item['responsive']['min_distance']:.3f}",
            "screen_jammed_min_distance_m": f"{item['jammed']['min_distance']:.3f}",
        })
    with (out_dir / "manifest.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(manifest[0].keys()))
        writer.writeheader()
        writer.writerows(manifest)
    print(f"Exported {len(manifest)} scenarios to {out_dir}")


def trial_to_json(trial: Trial) -> dict:
    data = asdict(trial)
    data["movement_a"]["approach_angle_deg"] = math.degrees(trial.movement_a.approach_angle)
    data["movement_b"]["approach_angle_deg"] = math.degrees(trial.movement_b.approach_angle)
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--app", type=Path, default=Path("build-release/app"))
    parser.add_argument("--net", type=Path, default=Path("scenarios/sumo/rit/osm.net.xml.gz"))
    parser.add_argument("--selection", choices=["screen", "legacy"], default="screen",
                        help="finalist selection; see the module docstring")
    parser.add_argument("--max-replay-distance", type=float, default=8.0,
                        help="screen selection: keep candidates whose non-responsive replay minimum distance "
                             "is at most this (m); 8 m matches the critical-region DCA threshold")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel app runs")
    parser.add_argument("--export-set", type=Path,
                        help="copy the evaluated scenarios to <dir>/C01, C02, ... (by rank) with a manifest.csv")
    parser.add_argument("--app-arg", action="append", default=[],
                        help="extra argument passed to every app run (repeatable), e.g. --app-arg=--car-following-model --app-arg=W99")
    parser.add_argument("--results-root", type=Path, default=Path("results/intersection-conflict-search"))
    parser.add_argument("--duration-ms", type=int, default=14000)
    parser.add_argument("--seed", type=int, default=12345)
    parser.add_argument("--max-movement-pairs", type=int, default=10)
    parser.add_argument("--offsets", default="-0.8,-0.4,0,0.4,0.8")
    parser.add_argument("--ignore-junction-prob", type=float, default=0.85)
    parser.add_argument("--finalists", type=int, default=4)
    parser.add_argument("--background-vehicles", type=int, default=10)
    parser.add_argument("--min-junction-degree", type=int, default=4)
    parser.add_argument("--context-radius", type=float, default=250.0)
    parser.add_argument("--visual-score-weight", type=float, default=0.45)
    parser.add_argument("--max-turn-angle", type=float, default=90.0)
    parser.add_argument("--min-background-routes", type=int, default=6)
    parser.add_argument("--min-responsive-improvement", type=float, default=5.0)
    parser.add_argument("--min-responsive-distance", type=float, default=8.0)
    parser.add_argument("--state-log-interval", type=int, default=50)
    parser.add_argument("--keep-scenarios", action="store_true")
    args = parser.parse_args()
    EXTRA_APP_ARGS.extend(args.app_arg)

    app = args.app.resolve()
    if not app.exists():
        raise SystemExit(f"app executable not found: {app}")
    net = args.net.resolve()
    if not net.exists():
        raise SystemExit(f"SUMO net not found: {net}")

    args.results_root.mkdir(parents=True, exist_ok=True)
    scenarios_root = args.results_root / "scenarios"
    replay_root = args.results_root / "replay-screen"
    final_root = args.results_root / "final-runs"
    vis_root = args.results_root / "visualizations"
    scenarios_root.mkdir(parents=True, exist_ok=True)
    replay_root.mkdir(parents=True, exist_ok=True)
    final_root.mkdir(parents=True, exist_ok=True)

    offsets = [float(v.strip()) for v in args.offsets.split(",") if v.strip()]
    movements = load_movements(net, args.context_radius, args.max_turn_angle)
    pairs = candidate_pairs(
        movements,
        args.max_movement_pairs,
        args.min_junction_degree,
        args.visual_score_weight,
    )
    background_by_pair = {
        (a.from_edge, a.to_edge, b.from_edge, b.to_edge): select_background_movements(
            movements, a, b, args.background_vehicles
        )
        for a, b in pairs
    }
    background_trips_by_pair = {}
    for a, b in pairs:
        key = (a.from_edge, a.to_edge, b.from_edge, b.to_edge)
        remaining = max(0, args.background_vehicles - len(background_by_pair[key]))
        background_trips_by_pair[key] = select_background_trips(
            net,
            a.junction_x,
            a.junction_y,
            remaining,
            args.context_radius * 1.5,
            2 + len(background_by_pair[key]),
        )
    rich_pairs = [
        (a, b)
        for a, b in pairs
        if (
            len(background_by_pair[(a.from_edge, a.to_edge, b.from_edge, b.to_edge)]) +
            len(background_trips_by_pair[(a.from_edge, a.to_edge, b.from_edge, b.to_edge)])
        ) >= args.min_background_routes
    ]
    if rich_pairs:
        pairs = rich_pairs
    if not pairs:
        raise SystemExit("No perpendicular connected movements found in the SUMO network.")

    replay_trials = []
    trial_index = 0
    pending_trials = []
    for a, b in pairs:
        approach_speed = 15.0
        dist_a = approach_distance(a)
        dist_b = approach_distance(b)
        target_arrival = max(3.0, dist_a / approach_speed, dist_b / approach_speed) + 0.6
        base_a = max(0.0, target_arrival - dist_a / approach_speed)
        base_b = max(0.0, target_arrival - dist_b / approach_speed)
        for offset in offsets:
            trial = Trial(
                index=trial_index,
                movement_a=a,
                movement_b=b,
                depart_a=max(0.0, base_a),
                depart_b=max(0.0, base_b + offset),
                background_movements=background_by_pair.get(
                    (a.from_edge, a.to_edge, b.from_edge, b.to_edge),
                    select_background_movements(movements, a, b, args.background_vehicles),
                ),
                background_trips=background_trips_by_pair.get(
                    (a.from_edge, a.to_edge, b.from_edge, b.to_edge),
                    [],
                ),
                sumocfg="",
            )
            scenario_dir = scenarios_root / f"candidate_{trial_index:03d}"
            sumocfg = write_scenario(trial, net, scenario_dir, args.ignore_junction_prob)
            trial.sumocfg = str(sumocfg)
            pending_trials.append(trial)
            trial_index += 1

    def screen(trial: Trial):
        run_dir = run_app(app, Path(trial.sumocfg), replay_root, f"candidate-{trial.index:03d}-replay",
                          "replay", args.duration_ms, args.seed, args.state_log_interval)
        return trial, run_dir

    print(f"Screening {len(pending_trials)} candidates with non-responsive replay runs...", flush=True)
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        for trial, run_dir in pool.map(screen, pending_trials):
            if run_dir:
                summary = distance_summary(run_dir)
                if math.isfinite(summary["min_distance"]):
                    replay_trials.append((summary["min_distance"], trial, run_dir, summary))

    if not replay_trials:
        raise SystemExit("No replay trials produced usable trajectories.")

    replay_trials.sort(key=lambda item: item[0])
    if args.selection == "screen":
        # Outcome-blind: a candidate qualifies by its non-responsive conflict alone.
        conflicting = [t for t in replay_trials if t[0] <= args.max_replay_distance]
        # Keep at most one offset per movement pair (the most severe), so the
        # set covers distinct junction geometries rather than near-duplicates.
        distinct, seen_pairs = [], set()
        for item in conflicting:
            trial = item[1]
            key = (trial.movement_a.from_edge, trial.movement_a.to_edge,
                   trial.movement_b.from_edge, trial.movement_b.to_edge)
            if key not in seen_pairs:
                seen_pairs.add(key)
                distinct.append(item)
        finalists = distinct[: max(1, args.finalists)]
        print(f"{len(conflicting)} replays within {args.max_replay_distance} m "
              f"({len(distinct)} distinct movement pairs); evaluating {len(finalists)}.", flush=True)
    else:
        finalists = replay_trials[: max(1, args.finalists)]

    def evaluate(item):
        _, trial, _, _ = item
        sumocfg = Path(trial.sumocfg)
        responsive_dir = run_app(app, sumocfg, final_root, f"candidate-{trial.index:03d}-responsive",
                                 "repaired-shadow", args.duration_ms, args.seed, args.state_log_interval)
        jammed_dir = run_app(app, sumocfg, final_root, f"candidate-{trial.index:03d}-jammed",
                             "repaired-shadow", args.duration_ms, args.seed, args.state_log_interval, attack=True)
        return responsive_dir, jammed_dir

    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        final_dirs = list(pool.map(evaluate, finalists))

    evaluated = []
    for (_, trial, replay_dir, replay_summary), (responsive_dir, jammed_dir) in zip(finalists, final_dirs):
        if not responsive_dir or not jammed_dir:
            continue
        responsive_summary = distance_summary(responsive_dir)
        jammed_summary = distance_summary(jammed_dir)
        controls = load_control_types(responsive_dir)
        jammed_controls = load_control_types(jammed_dir)
        intervention = "crossing_slow_down" in controls
        jam_suppressed = "crossing_slow_down" not in jammed_controls
        unsafe = min(replay_summary["min_distance"], jammed_summary["min_distance"])
        improvement = responsive_summary["min_distance"] - unsafe
        if args.selection == "legacy":
            if improvement < args.min_responsive_improvement:
                continue
            if responsive_summary["min_distance"] < args.min_responsive_distance:
                continue
            score = improvement + (8.0 if intervention else -20.0) + (6.0 if jam_suppressed else -4.0)
            score += args.visual_score_weight * (
                movement_visual_score(trial.movement_a) +
                movement_visual_score(trial.movement_b)
            ) * 0.5
        else:
            # Rank by how severe the unassisted conflict is, not by the V2V outcome.
            score = -replay_summary["min_distance"]
        evaluated.append({
            "score": score,
            "trial": trial,
            "replay_dir": str(replay_dir),
            "responsive_dir": str(responsive_dir),
            "jammed_dir": str(jammed_dir),
            "replay": replay_summary,
            "responsive": responsive_summary,
            "jammed": jammed_summary,
            "visual_score": (
                movement_visual_score(trial.movement_a) +
                movement_visual_score(trial.movement_b)
            ) * 0.5,
            "responsive_controls": sorted(controls),
            "jammed_controls": sorted(jammed_controls),
        })

    if not evaluated:
        raise SystemExit("Finalist trials did not produce complete replay/responsive/jammed runs.")

    evaluated.sort(key=lambda item: item["score"], reverse=True)
    candidates_json = args.results_root / "evaluated_candidates.json"
    candidates_json.write_text(
        json.dumps([
            {
                "rank": idx + 1,
                "score": item["score"],
                "trial": trial_to_json(item["trial"]),
                "runs": {
                    "replay": item["replay_dir"],
                    "responsive": item["responsive_dir"],
                    "jammed": item["jammed_dir"],
                },
                "metrics": {
                    "replay": item["replay"],
                    "responsive": item["responsive"],
                    "jammed": item["jammed"],
                    "visual_score": item["visual_score"],
                    "background_vehicles": (
                        len(item["trial"].background_movements) +
                        len(item["trial"].background_trips)
                    ),
                },
                "controls": {
                    "responsive": item["responsive_controls"],
                    "jammed": item["jammed_controls"],
                },
            }
            for idx, item in enumerate(evaluated)
        ], indent=2),
        encoding="utf-8",
    )
    if args.export_set:
        export_scenario_set(evaluated, net, args.export_set, args.selection)

    best = evaluated[0]
    best_json = args.results_root / "best_candidate.json"
    best_json.write_text(
        json.dumps({
            "score": best["score"],
            "trial": trial_to_json(best["trial"]),
            "runs": {
                "replay": best["replay_dir"],
                "responsive": best["responsive_dir"],
                "jammed": best["jammed_dir"],
            },
            "metrics": {
                "replay": best["replay"],
                "responsive": best["responsive"],
                "jammed": best["jammed"],
                "visual_score": best["visual_score"],
                "background_vehicles": (
                    len(best["trial"].background_movements) +
                    len(best["trial"].background_trips)
                ),
            },
            "controls": {
                "responsive": best["responsive_controls"],
                "jammed": best["jammed_controls"],
            },
        }, indent=2),
        encoding="utf-8",
    )

    subprocess.run([
        sys.executable,
        "tools/visualize_sumo_replay.py",
        "--runs",
        f"Non-responsive replay={best['replay_dir']}",
        f"Responsive crossing={best['responsive_dir']}",
        f"Jammed responsive={best['jammed_dir']}",
        "--vehicle-id", "1",
        "--lead-vehicle-id", "0",
        "--start", "0",
        "--end", str(args.duration_ms / 1000.0),
        "--output-dir", str(vis_root),
    ], check=False)

    if not args.keep_scenarios:
        for path in scenarios_root.iterdir():
            if path.is_dir() and str(path / "scenario.sumocfg") != best["trial"].sumocfg:
                shutil.rmtree(path, ignore_errors=True)

    print("\nIntersection conflict mining complete.")
    print(f"Best candidate: {best_json}")
    print(f"Accepted candidates: {candidates_json}")
    print(f"Score: {best['score']:.3f}")
    print(f"Replay min distance: {best['replay']['min_distance']:.2f} m at {best['replay']['time']} s")
    print(f"Responsive min distance: {best['responsive']['min_distance']:.2f} m at {best['responsive']['time']} s")
    print(f"Jammed min distance: {best['jammed']['min_distance']:.2f} m at {best['jammed']['time']} s")
    background_count = len(best["trial"].background_movements) + len(best["trial"].background_trips)
    print(f"Visual score: {best['visual_score']:.2f}; background vehicles: {background_count}")
    print(f"Visualization: {vis_root / 'responsiveness_replay.html'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
