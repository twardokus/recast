#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Generate a spatial V2V channel map for runtime lookup.

The output CSV is keyed by quantized SUMO coordinates rather than simulation
time. The C++ ``spatial-replay`` channel model can use it during closed-loop
SUMO runs where vehicle trajectories change in response to received messages.
"""

from __future__ import annotations

import argparse
import csv
import gzip
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any


REPO_ROOT = Path(__file__).resolve().parents[1]
LIGHT_SPEED = 299_792_458.0


def open_xml(path: Path):
    if path.suffix == ".gz":
        return gzip.open(path, "rt", errors="ignore")
    return path.open("rt", errors="ignore")


def parse_shape(value: str) -> list[tuple[float, float]]:
    points = []
    for token in value.split():
        x, y = token.split(",")[:2]
        points.append((float(x), float(y)))
    return points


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


def parse_edge_filter(values: list[str] | None) -> set[str]:
    if not values:
        return set()
    edge_ids: set[str] = set()
    for value in values:
        for part in value.split(","):
            clean = part.strip()
            if clean:
                edge_ids.add(clean)
    return edge_ids


def load_lane_points(net_path: Path,
                     sample_spacing_m: float,
                     max_points: int | None,
                     edge_filter: set[str] | None = None) -> list[dict[str, Any]]:
    root = ET.parse(open_xml(net_path)).getroot()
    samples: list[dict[str, Any]] = []
    seen_cells: set[tuple[int, int]] = set()
    for edge in root.findall("edge"):
        if edge.get("function"):
            continue
        if edge_filter and edge.get("id", "") not in edge_filter:
            continue
        for lane in edge.findall("lane"):
            shape = parse_shape(lane.get("shape", ""))
            if len(shape) < 2:
                continue
            length = path_length(shape)
            if length < sample_spacing_m:
                continue
            count = max(2, int(math.floor(length / sample_spacing_m)) + 1)
            for idx in range(count):
                s = min(length, idx * sample_spacing_m)
                x, y = interp(shape, s)
                cell = (round(x / sample_spacing_m), round(y / sample_spacing_m))
                if cell in seen_cells:
                    continue
                seen_cells.add(cell)
                samples.append({
                    "sample_id": len(samples),
                    "x": x,
                    "y": y,
                    "edge_id": edge.get("id", ""),
                    "lane_id": lane.get("id", ""),
                    "lane_pos": s,
                })
                if max_points is not None and len(samples) >= max_points:
                    return samples
    return samples


def noise_floor_dbm(bandwidth_hz: float, temperature_k: float, noise_figure_db: float) -> float:
    boltzmann = 1.380649e-23
    watts = boltzmann * temperature_k * bandwidth_hz
    return 10.0 * math.log10(watts / 1e-3) + noise_figure_db


def packet_success_probability(rss_dbm: float, sensitivity_dbm: float, transition_db: float) -> float:
    if not math.isfinite(rss_dbm):
        return 0.0
    x = (rss_dbm - sensitivity_dbm) / transition_db
    return 1.0 / (1.0 + math.exp(-x))


def free_space_gain_db(distance_m: float, frequency_hz: float) -> float:
    d = max(distance_m, 1.0)
    wavelength = LIGHT_SPEED / frequency_hz
    return -20.0 * math.log10(4.0 * math.pi * d / wavelength)


def path_gain_from_paths(paths: Any) -> float:
    import numpy as np

    coeffs = paths.a
    if isinstance(coeffs, tuple) and len(coeffs) == 2:
        real = np.asarray(coeffs[0])
        imag = np.asarray(coeffs[1])
        power = np.sum(real * real + imag * imag)
    else:
        arr = np.asarray(coeffs)
        power = np.sum(np.abs(arr) ** 2)
    if not np.isfinite(power) or power <= 0:
        return -math.inf
    return 10.0 * math.log10(float(power))


class SionnaEvaluator:
    def __init__(self, args: argparse.Namespace) -> None:
        import mitsuba as mi
        from sionna.rt import load_scene, PathSolver, PlanarArray, Receiver, Transmitter

        self.mi = mi
        self.Transmitter = Transmitter
        self.Receiver = Receiver
        self.scene = load_scene(str(args.scene))
        self.scene.tx_array = PlanarArray(num_rows=1, num_cols=1, pattern=args.antenna_pattern, polarization="V")
        self.scene.rx_array = self.scene.tx_array
        self.solver = PathSolver()
        self.args = args

    def path_gain_db(self, tx: tuple[float, float, float], rx: tuple[float, float, float]) -> float:
        for name in ("tx", "rx"):
            try:
                self.scene.remove(name)
            except Exception:
                pass
        tx_dev = self.Transmitter(name="tx", position=self.mi.Point3f(*tx), orientation=self.mi.Point3f(0, 0, 0))
        rx_dev = self.Receiver(name="rx", position=self.mi.Point3f(*rx), orientation=self.mi.Point3f(0, 0, 0))
        self.scene.add(tx_dev)
        self.scene.add(rx_dev)
        try:
            tx_dev.look_at(rx_dev)
        except Exception:
            pass
        paths = self.solver(
            self.scene,
            max_depth=self.args.max_depth,
            samples_per_src=self.args.samples_per_src,
            los=not self.args.no_los,
            specular_reflection=not self.args.no_specular_reflection,
            diffuse_reflection=self.args.diffuse_reflection,
            refraction=not self.args.no_refraction,
            seed=self.args.seed,
        )
        return path_gain_from_paths(paths)


def generate(args: argparse.Namespace) -> None:
    if args.cell_size_m <= 0:
        raise SystemExit("--cell-size-m must be positive")
    samples = load_lane_points(args.net, args.sample_spacing_m, args.max_points, parse_edge_filter(args.edge_id))
    if len(samples) < 2:
        raise SystemExit("not enough lane samples to build a channel map")

    evaluator = None if args.mode == "free-space" else SionnaEvaluator(args)
    noise_dbm = noise_floor_dbm(args.bandwidth_hz, args.temperature_k, args.noise_figure_db)
    args.output.parent.mkdir(parents=True, exist_ok=True)

    with args.output.open("w", newline="") as f:
        f.write(f"# cell_size_m={args.cell_size_m}\n")
        f.write(f"# coordinate_frame=sumo\n")
        f.write(f"# scene_origin_x={args.scene_origin_x}\n")
        f.write(f"# scene_origin_y={args.scene_origin_y}\n")
        f.write(f"# source_net={args.net}\n")
        writer = csv.DictWriter(f, fieldnames=[
            "sender_cell_x", "sender_cell_y", "receiver_cell_x", "receiver_cell_y",
            "sender_x", "sender_y", "receiver_x", "receiver_y",
            "sender_edge_id", "sender_lane_id", "sender_lane_pos",
            "receiver_edge_id", "receiver_lane_id", "receiver_lane_pos",
            "delivered", "distance_m", "path_gain_db", "rss_dbm", "sinr_db",
            "packet_success_probability", "channel_model", "detail",
        ])
        writer.writeheader()

        row_count = 0
        for tx in samples:
            for rx in samples:
                if tx["sample_id"] == rx["sample_id"]:
                    continue
                d = dist((tx["x"], tx["y"]), (rx["x"], rx["y"]))
                if d > args.max_distance_m:
                    continue
                if evaluator is None:
                    gain_db = free_space_gain_db(d, args.carrier_frequency_hz)
                    model = "free-space-map"
                else:
                    tx_pos = (tx["x"] - args.scene_origin_x, tx["y"] - args.scene_origin_y, args.antenna_height_m)
                    rx_pos = (rx["x"] - args.scene_origin_x, rx["y"] - args.scene_origin_y, args.antenna_height_m)
                    gain_db = evaluator.path_gain_db(tx_pos, rx_pos)
                    model = "sionna-rt-map"
                rss_dbm = args.tx_power_dbm + gain_db
                sinr_db = rss_dbm - noise_dbm
                psr = packet_success_probability(rss_dbm, args.rx_sensitivity_dbm, args.per_transition_db)
                writer.writerow({
                    "sender_cell_x": round(tx["x"] / args.cell_size_m),
                    "sender_cell_y": round(tx["y"] / args.cell_size_m),
                    "receiver_cell_x": round(rx["x"] / args.cell_size_m),
                    "receiver_cell_y": round(rx["y"] / args.cell_size_m),
                    "sender_x": f"{tx['x']:.6f}",
                    "sender_y": f"{tx['y']:.6f}",
                    "receiver_x": f"{rx['x']:.6f}",
                    "receiver_y": f"{rx['y']:.6f}",
                    "sender_edge_id": tx["edge_id"],
                    "sender_lane_id": tx["lane_id"],
                    "sender_lane_pos": f"{tx['lane_pos']:.6f}",
                    "receiver_edge_id": rx["edge_id"],
                    "receiver_lane_id": rx["lane_id"],
                    "receiver_lane_pos": f"{rx['lane_pos']:.6f}",
                    "delivered": int(psr >= args.delivery_threshold),
                    "distance_m": f"{d:.6f}",
                    "path_gain_db": f"{gain_db:.6f}" if math.isfinite(gain_db) else "-inf",
                    "rss_dbm": f"{rss_dbm:.6f}" if math.isfinite(rss_dbm) else "-inf",
                    "sinr_db": f"{sinr_db:.6f}" if math.isfinite(sinr_db) else "-inf",
                    "packet_success_probability": f"{psr:.6f}",
                    "channel_model": model,
                    "detail": f"sample_spacing_m={args.sample_spacing_m};max_distance_m={args.max_distance_m}",
                })
                row_count += 1
                if args.max_links is not None and row_count >= args.max_links:
                    return


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--net", type=Path, required=True, help="SUMO net XML or XML.GZ file.")
    parser.add_argument("--scene", type=Path, required=True, help="Sionna/Mitsuba scene XML.")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=["sionna", "free-space"], default="sionna")
    parser.add_argument("--scene-origin-x", type=float, required=True, help="SUMO x coordinate subtracted when scene was built.")
    parser.add_argument("--scene-origin-y", type=float, required=True, help="SUMO y coordinate subtracted when scene was built.")
    parser.add_argument("--sample-spacing-m", type=float, default=10.0)
    parser.add_argument("--cell-size-m", type=float, default=10.0)
    parser.add_argument("--max-distance-m", type=float, default=250.0)
    parser.add_argument("--max-points", type=int, help="Limit lane samples for smoke tests.")
    parser.add_argument("--max-links", type=int, help="Limit evaluated links for smoke tests.")
    parser.add_argument("--edge-id", action="append", help="Restrict lane samples to one or more SUMO edge ids. May be repeated or comma-separated.")
    parser.add_argument("--antenna-height-m", type=float, default=1.5)
    parser.add_argument("--carrier-frequency-hz", type=float, default=5.92e9)
    parser.add_argument("--bandwidth-hz", type=float, default=10e6)
    parser.add_argument("--temperature-k", type=float, default=293.0)
    parser.add_argument("--noise-figure-db", type=float, default=9.0)
    parser.add_argument("--tx-power-dbm", type=float, default=23.0)
    parser.add_argument("--rx-sensitivity-dbm", type=float, default=-90.0)
    parser.add_argument("--per-transition-db", type=float, default=1.5)
    parser.add_argument("--delivery-threshold", type=float, default=0.5)
    parser.add_argument("--antenna-pattern", default="iso")
    parser.add_argument("--max-depth", type=int, default=1)
    parser.add_argument("--samples-per-src", type=int, default=1000)
    parser.add_argument("--diffuse-reflection", action="store_true")
    parser.add_argument("--no-los", action="store_true")
    parser.add_argument("--no-specular-reflection", action="store_true")
    parser.add_argument("--no-refraction", action="store_true")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    os.environ.setdefault("MPLCONFIGDIR", str(REPO_ROOT / "sionna-testing" / "osm-artifacts" / "cache" / "matplotlib"))
    os.environ.setdefault("DRJIT_CACHE_DIR", str(REPO_ROOT / "sionna-testing" / "osm-artifacts" / "cache" / "drjit"))
    generate(args)


if __name__ == "__main__":
    main()
