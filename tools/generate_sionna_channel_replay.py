#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Generate replayable V2V channel events from logged trajectories.

The output CSV can be consumed by the C++ runner with:

  --channel-model replay --channel-replay-csv channel_replay.csv

By default this tool uses Sionna RT. A free-space mode is provided for local
pipeline checks when Sionna is not installed, but those rows should not be used
as ray-tracing evidence.
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from typing import Any


LIGHT_SPEED = 299_792_458.0


def read_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def as_float(row: dict[str, str], key: str, default: float = math.nan) -> float:
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return default


def as_int(row: dict[str, str], key: str) -> int:
    return int(float(row.get(key, "0") or 0))


def position(row: dict[str, str], height_m: float, coordinate_source: str) -> tuple[float, float, float]:
    sim_x = as_float(row, "sim_x")
    sim_y = as_float(row, "sim_y")
    local_x = as_float(row, "local_x")
    local_y = as_float(row, "local_y")

    use_local = coordinate_source == "local"
    if coordinate_source == "auto":
        sim_is_zero_placeholder = (
            math.isfinite(sim_x)
            and math.isfinite(sim_y)
            and abs(sim_x) < 1e-9
            and abs(sim_y) < 1e-9
            and not row.get("edge_id")
        )
        use_local = math.isfinite(local_x) and math.isfinite(local_y) and (
            not math.isfinite(sim_x)
            or not math.isfinite(sim_y)
            or sim_is_zero_placeholder
        )

    if use_local:
        x, y = local_x, local_y
    else:
        x, y = sim_x, sim_y

    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError(f"trajectory row lacks finite sim_x/sim_y or local_x/local_y: {row}")
    return x, y, height_m


def distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def noise_floor_dbm(bandwidth_hz: float, temperature_k: float, noise_figure_db: float) -> float:
    boltzmann = 1.380649e-23
    watts = boltzmann * temperature_k * bandwidth_hz
    return 10.0 * math.log10(watts / 1e-3) + noise_figure_db


def free_space_gain_db(distance_m: float, frequency_hz: float) -> float:
    d = max(distance_m, 1.0)
    wavelength = LIGHT_SPEED / frequency_hz
    return -20.0 * math.log10(4.0 * math.pi * d / wavelength)


def load_trajectory_epochs(rows: list[dict[str, str]], interval_ms: int) -> list[tuple[float, list[dict[str, str]]]]:
    by_time: dict[int, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        time_s = as_float(row, "time")
        if not math.isfinite(time_s):
            continue
        time_ms = int(round(time_s * 1000.0))
        if interval_ms > 0 and time_ms % interval_ms != 0:
            continue
        by_time[time_ms].append(row)
    return [(time_ms / 1000.0, by_time[time_ms]) for time_ms in sorted(by_time)]


class FreeSpaceEvaluator:
    def __init__(self, args: argparse.Namespace) -> None:
        self.frequency_hz = args.carrier_frequency_hz

    def path_gain_db(self, tx: tuple[float, float, float], rx: tuple[float, float, float]) -> float:
        return free_space_gain_db(distance(tx, rx), self.frequency_hz)


class SionnaEvaluator:
    def __init__(self, args: argparse.Namespace) -> None:
        try:
            import mitsuba as mi
            from sionna.rt import load_scene, PathSolver, PlanarArray, Receiver, Transmitter
        except ImportError as exc:
            raise SystemExit(
                "Sionna RT is not installed. Install sionna-rt, or use --mode free-space "
                "only for pipeline checks."
            ) from exc

        self.mi = mi
        self.Transmitter = Transmitter
        self.Receiver = Receiver
        if args.empty_scene:
            self.scene = load_scene()
        else:
            if args.scene is None:
                raise SystemExit("--scene is required for --mode sionna unless --empty-scene is used")
            self.scene = load_scene(str(args.scene))
        self.scene.tx_array = PlanarArray(num_rows=1, num_cols=1, pattern=args.antenna_pattern, polarization="V")
        self.scene.rx_array = self.scene.tx_array
        self.solver = PathSolver()
        self.max_depth = args.max_depth
        self.samples_per_src = args.samples_per_src
        self.los = not args.no_los
        self.specular_reflection = not args.no_specular_reflection
        self.diffuse_reflection = args.diffuse_reflection
        self.refraction = not args.no_refraction
        self.seed = args.seed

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
            max_depth=self.max_depth,
            samples_per_src=self.samples_per_src,
            los=self.los,
            specular_reflection=self.specular_reflection,
            diffuse_reflection=self.diffuse_reflection,
            refraction=self.refraction,
            seed=self.seed,
        )

        return path_gain_from_paths(paths)


def path_gain_from_paths(paths: Any) -> float:
    try:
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
    except Exception as exc:
        raise RuntimeError(f"failed to extract path gain from Sionna Paths object: {exc}") from exc


def packet_success_probability(rss_dbm: float, sensitivity_dbm: float, transition_db: float) -> float:
    if not math.isfinite(rss_dbm):
        return 0.0
    if transition_db <= 0:
        return 1.0 if rss_dbm >= sensitivity_dbm else 0.0
    x = (rss_dbm - sensitivity_dbm) / transition_db
    return 1.0 / (1.0 + math.exp(-x))


def generate(args: argparse.Namespace) -> None:
    rows = read_rows(args.trajectories)
    epochs = load_trajectory_epochs(rows, args.interval_ms)
    evaluator = SionnaEvaluator(args) if args.mode == "sionna" else FreeSpaceEvaluator(args)
    noise_dbm = noise_floor_dbm(args.bandwidth_hz, args.temperature_k, args.noise_figure_db)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as f:
        fieldnames = [
            "time",
            "sender_id",
            "receiver_id",
            "delivered",
            "distance_m",
            "path_gain_db",
            "rss_dbm",
            "sinr_db",
            "packet_success_probability",
            "channel_model",
            "detail",
        ]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()

        for time_s, epoch_rows in epochs:
            vehicles = sorted(epoch_rows, key=lambda row: as_int(row, "vehicle_id"))
            for tx_row in vehicles:
                tx_id = as_int(tx_row, "vehicle_id")
                if args.sender_id is not None and tx_id != args.sender_id:
                    continue
                tx_pos = position(tx_row, args.antenna_height_m, args.coordinate_source)
                for rx_row in vehicles:
                    rx_id = as_int(rx_row, "vehicle_id")
                    if tx_id == rx_id:
                        continue
                    if args.receiver_ids and rx_id not in args.receiver_ids:
                        continue
                    rx_pos = position(rx_row, args.antenna_height_m, args.coordinate_source)
                    d = distance(tx_pos, rx_pos)
                    if d > args.max_distance_m:
                        continue

                    gain_db = evaluator.path_gain_db(tx_pos, rx_pos)
                    rss_dbm = args.tx_power_dbm + gain_db
                    sinr_db = rss_dbm - noise_dbm
                    psr = packet_success_probability(rss_dbm, args.rx_sensitivity_dbm, args.per_transition_db)
                    writer.writerow({
                        "time": f"{time_s:.3f}",
                        "sender_id": tx_id,
                        "receiver_id": rx_id,
                        "delivered": int(psr >= args.delivery_threshold),
                        "distance_m": f"{d:.6f}",
                        "path_gain_db": f"{gain_db:.6f}" if math.isfinite(gain_db) else "-inf",
                        "rss_dbm": f"{rss_dbm:.6f}" if math.isfinite(rss_dbm) else "-inf",
                        "sinr_db": f"{sinr_db:.6f}" if math.isfinite(sinr_db) else "-inf",
                        "packet_success_probability": f"{psr:.6f}",
                        "channel_model": "sionna-rt" if args.mode == "sionna" else "free-space",
                        "detail": f"interval_ms={args.interval_ms}",
                    })


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectories", type=Path, required=True, help="Input trajectories.csv from a simulation run.")
    parser.add_argument("--output", type=Path, required=True, help="Output replay channel CSV.")
    parser.add_argument("--mode", choices=["sionna", "free-space"], default="sionna")
    parser.add_argument("--scene", type=Path, help="Sionna/Mitsuba scene XML for --mode sionna.")
    parser.add_argument("--empty-scene", action="store_true", help="Use Sionna's empty scene for LOS pipeline checks.")
    parser.add_argument("--coordinate-source", choices=["auto", "sim", "local"], default="auto")
    parser.add_argument("--interval-ms", type=int, default=100, help="Trajectory timestamps to evaluate.")
    parser.add_argument("--max-distance-m", type=float, default=1000.0)
    parser.add_argument("--antenna-height-m", type=float, default=1.5)
    parser.add_argument("--carrier-frequency-hz", type=float, default=5.92e9)
    parser.add_argument("--bandwidth-hz", type=float, default=10e6)
    parser.add_argument("--temperature-k", type=float, default=293.0)
    parser.add_argument("--noise-figure-db", type=float, default=9.0)
    parser.add_argument("--tx-power-dbm", type=float, default=23.0)
    parser.add_argument("--rx-sensitivity-dbm", type=float, default=-90.0)
    parser.add_argument("--per-transition-db", type=float, default=1.5)
    parser.add_argument("--delivery-threshold", type=float, default=0.5)
    parser.add_argument("--sender-id", type=int, help="If set, only emit channel rows for broadcasts from this sender.")
    parser.add_argument("--receiver-ids", type=int, nargs="*", default=[], help="Optional receiver ID allow-list.")
    parser.add_argument("--antenna-pattern", default="iso")
    parser.add_argument("--max-depth", type=int, default=3)
    parser.add_argument("--samples-per-src", type=int, default=100_000)
    parser.add_argument("--diffuse-reflection", action="store_true")
    parser.add_argument("--no-los", action="store_true")
    parser.add_argument("--no-specular-reflection", action="store_true")
    parser.add_argument("--no-refraction", action="store_true")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()

    if args.interval_ms < 0:
        raise SystemExit("--interval-ms must be nonnegative")
    generate(args)


if __name__ == "__main__":
    main()
