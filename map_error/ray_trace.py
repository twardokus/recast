# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""
ray_trace.py

Overview

	Ray traces the scenes of a unity_scene.py run and writes one channel map
	per scene: path gain, RSS and delivery probability between every pair of
	lane cells, as the CSV the simulator's spatial-replay channel model reads
	(channel-map-csv).

Usage

	python map_error/ray_trace.py RUN [--radius 370] [--jobs 1] [--noise-check] [--rich]

		RUN             folder written by unity_scene.py; every scene in it is traced
		--radius        half-size in metres of the square of lane cells around the map centre
		--jobs          scenes traced in parallel
		--noise-check   also trace the baseline with another solver seed (ray tracing noise)
		--rich          two bounces and diffraction, into channel_maps_rich/ (sensitivity check)

	Finished scenes are skipped, so a stopped run resumes where it left off.
	A scene at --radius 370 takes about 2 min on one GPU (RTX 4060 Ti); the
	first run on a machine is several times slower while Dr.Jit compiles and
	caches its kernels.

Outputs (in RUN/channel_maps)

	<scene>.csv     baseline, each variant, freespace (no buildings), baseline_seed43
	<scene>.npz     sample positions and the gain matrix [tx, rx] in dB (raw_gains: before merging)
	run.log

Model

	Samples: one point per 10 m cell touched by a lane (junction interiors
	included), 1.5 m above the exported terrain. Links up to 250 m; two
	vehicles in one cell get a free-space link at 5 m.

	Sionna RT at 5.92 GHz: line of sight, one specular reflection and
	refraction, with the scene's ITU materials. One solver call per
	transmitter with only its in-range receivers and a 10M candidate path
	budget, since an overflowing budget silently drops paths. Copies of one
	ground reflection from neighbouring terrain facets are merged.

	Link budget: 22 dBm effective transmit power (12 dBm + 5 dBi + 5 dBi),
	noise of 10 MHz at 293 K plus a 9 dB noise figure, and a delivery
	probability logistic in RSS around -90 dBm with a 1.5 dB scale, as in
	tools/generate_sionna_channel_map.py; delivered = probability >= 0.5.

Requirements

	Python with sionna-rt 2.x, numpy (map_error/.venv).
"""

import argparse
import csv
import gzip
import json
import math
import os
import time
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
NET = REPO / "scenarios/sumo/rit/osm.net.xml.gz"

CELL_M = 10.0
MAX_DIST_M = 250.0
SAME_CELL_M = 5.0
ANTENNA_M = 1.5
FREQ_HZ = 5.92e9
BANDWIDTH_HZ = 10e6
TEMPERATURE_K = 293.0
NOISE_FIGURE_DB = 9.0
TX_DBM = 22.0
SENSITIVITY_DBM = -90.0
TRANSITION_DB = 1.5
DELIVERY_P = 0.5
SAMPLES_PER_SRC = 3_000_000
PATHS_PER_SRC = 10_000_000
SEED = 42
NOISE_SEED = 43
DEDUP_TAU_S = 0.05e-9


def free_space_gain_db(d):
    return -20.0 * math.log10(4.0 * math.pi * max(d, 1.0) / (299_792_458.0 / FREQ_HZ))


def success_probability(rss):
    return (
        1.0 / (1.0 + math.exp(-(rss - SENSITIVITY_DBM) / TRANSITION_DB))
        if math.isfinite(rss)
        else 0.0
    )


def lane_samples(origin, radius):

    ox, oy = origin
    r = radius + CELL_M
    best = {}
    for edge in (
        ET.parse(gzip.open(NET, "rt", errors="ignore")).getroot().findall("edge")
    ):
        if edge.get("function") in ("walkingarea", "crossing"):
            continue
        for lane in edge.findall("lane"):
            shape = np.array(
                [
                    tuple(map(float, p.split(",")[:2]))
                    for p in lane.get("shape", "").split()
                ]
            )
            if (
                len(shape) < 2
                or shape[:, 0].max() < ox - r
                or shape[:, 0].min() > ox + r
                or shape[:, 1].max() < oy - r
                or shape[:, 1].min() > oy + r
            ):
                continue
            seg = np.diff(shape, axis=0)
            seg_len = np.hypot(seg[:, 0], seg[:, 1])
            cum = np.r_[0.0, np.cumsum(seg_len)]
            s_all = np.arange(0.0, cum[-1] + 1e-9, 1.0)
            k = np.clip(np.searchsorted(cum, s_all, side="right") - 1, 0, len(seg) - 1)
            u = np.where(
                seg_len[k] > 1e-9, (s_all - cum[k]) / np.maximum(seg_len[k], 1e-9), 0.0
            )
            pts = shape[k] + seg[k] * u[:, None]
            cx, cy = np.round(pts[:, 0] / CELL_M).astype(int), np.round(
                pts[:, 1] / CELL_M
            ).astype(int)
            dist = np.hypot(pts[:, 0] - cx * CELL_M, pts[:, 1] - cy * CELL_M)
            for i in range(len(pts)):
                c = (cx[i], cy[i])
                if c not in best or dist[i] < best[c][0]:
                    best[c] = (
                        dist[i],
                        {
                            "x": float(pts[i, 0]),
                            "y": float(pts[i, 1]),
                            "edge_id": edge.get("id", ""),
                            "lane_id": lane.get("id", ""),
                            "lane_pos": float(s_all[i]),
                        },
                    )
    samples = [v[1] for _, v in sorted(best.items())]
    return [
        s for s in samples if abs(s["x"] - ox) <= radius and abs(s["y"] - oy) <= radius
    ]


def ground_height(scene_dir, xs, ys):

    __import__("sionna.rt")
    import mitsuba as mi

    scene = mi.load_dict(
        {
            "type": "scene",
            "t": {"type": "ply", "filename": str(scene_dir / "meshes/ground.ply")},
        }
    )
    n = len(xs)
    rays = mi.Ray3f(
        mi.Point3f(
            mi.Float(xs.astype(np.float32)),
            mi.Float(ys.astype(np.float32)),
            mi.Float(np.full(n, 10000.0, np.float32)),
        ),
        mi.Vector3f(0, 0, -1),
    )
    si = scene.ray_intersect(rays)
    return np.where(np.array(si.is_valid()), np.array(si.p.z), np.nan)


def pair_powers(paths):

    re, im = (np.asarray(t) for t in paths.a)
    pw = (re * re + im * im).sum(axis=(1, 3))
    tau = np.asarray(paths.tau)
    obj = np.asarray(paths.objects).astype(np.int64)
    inter = np.asarray(paths.interactions).astype(np.int64)
    raw = pw.sum(axis=-1)
    merged = np.zeros_like(raw)
    for t in range(pw.shape[1]):
        r, k = np.nonzero(pw[:, t, :] > 0)
        if len(r) == 0:
            continue
        key = np.zeros(len(r), np.int64)
        for d in range(obj.shape[0]):
            key = key * 1_000_003 + obj[d, r, t, k] * 64 + inter[d, r, t, k]
        tt = tau[r, t, k]
        order = np.lexsort((tt, key, r))
        r, key, tt, p = r[order], key[order], tt[order], pw[r[order], t, k[order]]
        new = np.ones(len(r), bool)
        new[1:] = (
            (r[1:] != r[:-1]) | (key[1:] != key[:-1]) | (np.diff(tt) >= DEDUP_TAU_S)
        )
        starts = np.nonzero(new)[0]
        merged[:, t] = np.bincount(
            r[starts], weights=np.maximum.reduceat(p, starts), minlength=pw.shape[0]
        )
    return raw, merged


def ray_trace(name, scene_dir, pos, seed, rich):
    import mitsuba as mi
    from sionna.rt import PathSolver, PlanarArray, Receiver, Transmitter, load_scene

    scene = load_scene(str(scene_dir / "scene.xml"))
    scene.frequency = FREQ_HZ
    scene.bandwidth = BANDWIDTH_HZ
    scene.tx_array = scene.rx_array = PlanarArray(
        num_rows=1, num_cols=1, pattern="iso", polarization="V"
    )
    solver = PathSolver()
    n = len(pos)
    gains, raw_gains = np.full((n, n), -np.inf), np.full((n, n), -np.inf)
    d = np.hypot(pos[:, None, 0] - pos[None, :, 0], pos[:, None, 1] - pos[None, :, 1])
    t0 = time.time()
    for i in range(n):
        rx = np.nonzero(d[i] <= MAX_DIST_M)[0]
        rx = rx[rx != i]
        if len(rx) == 0:
            continue
        for k, j in enumerate(rx):
            scene.add(Receiver(name=f"rx{k}", position=mi.Point3f(*map(float, pos[j]))))
        scene.add(Transmitter(name="tx", position=mi.Point3f(*map(float, pos[i]))))
        paths = solver(
            scene,
            max_depth=2 if rich else 1,
            samples_per_src=SAMPLES_PER_SRC,
            max_num_paths_per_src=PATHS_PER_SRC,
            los=True,
            specular_reflection=True,
            diffuse_reflection=False,
            refraction=True,
            diffraction=rich,
            edge_diffraction=rich,
            seed=seed,
        )
        raw, merged = pair_powers(paths)
        with np.errstate(divide="ignore"):
            gains[i, rx] = 10 * np.log10(merged[:, 0])
            raw_gains[i, rx] = 10 * np.log10(raw[:, 0])
        scene.remove("tx")
        for k in range(len(rx)):
            scene.remove(f"rx{k}")
        if (i + 1) % 250 == 0:
            print(
                f"  {name}: transmitter {i + 1}/{n}, {time.time() - t0:.0f}s",
                flush=True,
            )
    return gains, raw_gains


def write_csv(path, scene_dir, samples, gains, origin, model, rich):
    noise = (
        10.0 * math.log10(1.380649e-23 * TEMPERATURE_K * BANDWIDTH_HZ / 1e-3)
        + NOISE_FIGURE_DB
    )
    same_cell = free_space_gain_db(SAME_CELL_M)
    with open(path, "w", newline="") as f:
        f.write(
            f"# cell_size_m={CELL_M}\n# coordinate_frame=sumo\n# scene_origin_x={origin[0]}\n# scene_origin_y={origin[1]}\n"
        )
        f.write(f"# source_net={NET.relative_to(REPO)}\n# source_scene={scene_dir}\n")
        f.write(
            f"# carrier_frequency_hz={FREQ_HZ} tx_power_dbm={TX_DBM} antenna_height_above_ground_m={ANTENNA_M} "
            f"max_depth={2 if rich else 1} refraction=True diffraction={rich} samples_per_src={SAMPLES_PER_SRC}\n"
        )
        w = csv.writer(f)
        w.writerow(
            [
                "sender_cell_x",
                "sender_cell_y",
                "receiver_cell_x",
                "receiver_cell_y",
                "sender_x",
                "sender_y",
                "receiver_x",
                "receiver_y",
                "sender_edge_id",
                "sender_lane_id",
                "sender_lane_pos",
                "receiver_edge_id",
                "receiver_lane_id",
                "receiver_lane_pos",
                "delivered",
                "distance_m",
                "path_gain_db",
                "rss_dbm",
                "sinr_db",
                "packet_success_probability",
                "channel_model",
                "detail",
            ]
        )
        fmt = lambda v: f"{v:.6f}" if math.isfinite(v) else "-inf"
        for i, tx in enumerate(samples):
            for j, rx in enumerate(samples):
                if i == j:
                    d, g = SAME_CELL_M, same_cell
                else:
                    d = math.hypot(tx["x"] - rx["x"], tx["y"] - rx["y"])
                    if d > MAX_DIST_M:
                        continue
                    g = gains[i, j]
                rss = TX_DBM + g
                p = success_probability(rss)
                w.writerow(
                    [
                        round(tx["x"] / CELL_M),
                        round(tx["y"] / CELL_M),
                        round(rx["x"] / CELL_M),
                        round(rx["y"] / CELL_M),
                        f"{tx['x']:.6f}",
                        f"{tx['y']:.6f}",
                        f"{rx['x']:.6f}",
                        f"{rx['y']:.6f}",
                        tx["edge_id"],
                        tx["lane_id"],
                        f"{tx['lane_pos']:.6f}",
                        rx["edge_id"],
                        rx["lane_id"],
                        f"{rx['lane_pos']:.6f}",
                        int(p >= DELIVERY_P),
                        f"{d:.6f}",
                        fmt(g),
                        fmt(rss),
                        fmt(rss - noise),
                        f"{p:.6f}",
                        model,
                        "same_cell_free_space"
                        if i == j
                        else f"sampling=cell-cover;sample_spacing_m={CELL_M};max_distance_m={MAX_DIST_M}",
                    ]
                )


def run(name, scene_dir, out, radius, seed, rich, freespace):

    t0 = time.time()
    origin = tuple(
        json.load(open(scene_dir / "scene_meta.json"))[k]
        for k in ("origin_x", "origin_y")
    )
    samples = lane_samples(origin, radius)
    xs = np.array([s["x"] - origin[0] for s in samples])
    ys = np.array([s["y"] - origin[1] for s in samples])
    z = ground_height(scene_dir, xs, ys)
    keep = ~np.isnan(z)
    samples, xs, ys, z = (
        [s for s, k in zip(samples, keep) if k],
        xs[keep],
        ys[keep],
        z[keep],
    )
    pos = np.c_[xs, ys, z + ANTENNA_M]
    if freespace:
        d = np.hypot(xs[:, None] - xs[None, :], ys[:, None] - ys[None, :])
        gains = raw_gains = np.vectorize(free_space_gain_db)(d)
    else:
        gains, raw_gains = ray_trace(name, scene_dir, pos, seed, rich)
    model = "free-space-map" if freespace else "sionna-rt-map"
    write_csv(out / f"{name}.csv.tmp", scene_dir, samples, gains, origin, model, rich)
    np.savez_compressed(
        out / f"{name}.npz",
        pos=pos,
        gains=gains,
        raw_gains=raw_gains,
        x=xs + origin[0],
        y=ys + origin[1],
        lane=np.array([s["lane_id"] for s in samples]),
    )
    os.replace(out / f"{name}.csv.tmp", out / f"{name}.csv")
    return f"{name}: {len(samples)} samples, {time.time() - t0:.0f}s"


def main():
    ap = argparse.ArgumentParser(
        description="channel maps for the scenes of a unity_scene.py run (details in the module docstring)"
    )
    ap.add_argument("run", type=Path)
    ap.add_argument("--radius", type=float, default=370.0)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--noise-check", action="store_true")
    ap.add_argument("--rich", action="store_true")
    a = ap.parse_args()

    base = a.run / "scene_baseline"
    if not (base / "scene.xml").exists():
        raise SystemExit(
            f"{base} not found: RUN must be a unity_scene.py output folder"
        )
    g = json.load(open(base / "scene_meta.json"))["ground"]
    if a.radius > g["step"] * (g["n"] - 1) / 2 - CELL_M:
        raise SystemExit(
            f"--radius {a.radius} reaches past the exported terrain ({g['step'] * (g['n'] - 1) / 2:.0f} m half-size)"
        )
    out = a.run / ("channel_maps_rich" if a.rich else "channel_maps")
    out.mkdir(exist_ok=True)

    tasks = [("freespace", base, SEED, True), ("baseline", base, SEED, False)]
    if a.noise_check:
        tasks.append((f"baseline_seed{NOISE_SEED}", base, NOISE_SEED, False))
    if (a.run / "scenes").exists():
        tasks += [
            (p.name, p, SEED, False)
            for p in sorted((a.run / "scenes").iterdir())
            if (p / "scene.xml").exists()
        ]
    tasks = [t for t in tasks if not (out / f"{t[0]}.csv").exists()]
    print(f"{len(tasks)} scenes to trace into {out}", flush=True)
    t0 = time.time()
    with ProcessPoolExecutor(a.jobs, max_tasks_per_child=1) as pool, open(
        out / "run.log", "a"
    ) as log:
        futures = {
            pool.submit(run, name, scene, out, a.radius, seed, a.rich, free): name
            for name, scene, seed, free in tasks
        }
        for k, f in enumerate(as_completed(futures), 1):
            try:
                msg = f.result()
            except Exception as e:
                msg = f"{futures[f]}: FAILED {type(e).__name__}: {e}"
            msg = f"{time.strftime('%H:%M:%S')} [{k}/{len(tasks)}] {msg}"
            print(msg, flush=True)
            log.write(msg + "\n")
            log.flush()
    print(f"done in {(time.time() - t0) / 60:.1f} min", flush=True)


if __name__ == "__main__":
    main()
