# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Channel-map backend for rt_selfcheck.py and radio_figures.py.

Usage: python channel_map.py --scene-dir <exported scene> --net <osm.net.xml.gz> --output <csv> [--mode sionna|free-space] [options]

Spatial channel map for the simulator's spatial-replay model, in the CSV format of
tools/generate_sionna_channel_map.py (whose sampling, link budget and CSV code are reused). Differences:
the scene carrier frequency is set (the tool leaves Sionna at its 3.5 GHz default), antennas sit at
terrain + antenna height, and one solver call covers a batch of transmitters to all receivers.
"""

import argparse
import csv
import importlib.util
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
os.environ.setdefault("DRJIT_CACHE_DIR", str(HERE.parent / "out" / "cache" / "drjit"))
os.environ.setdefault("MPLCONFIGDIR", str(HERE.parent / "out" / "cache" / "matplotlib"))

_spec = importlib.util.spec_from_file_location(
    "gen", REPO / "tools" / "generate_sionna_channel_map.py"
)
gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gen)


class Ground:
    def __init__(self, scene_dir: Path):
        importlib.import_module("sionna.rt")
        import mitsuba as mi

        self.mi = mi
        self.scene = mi.load_dict(
            {
                "type": "scene",
                "t": {
                    "type": "ply",
                    "filename": str(scene_dir / "meshes" / "ground.ply"),
                },
            }
        )

    def height(self, xs, ys):
        mi = self.mi
        n = len(xs)
        rays = mi.Ray3f(
            mi.Point3f(
                mi.Float(np.asarray(xs, np.float32)),
                mi.Float(np.asarray(ys, np.float32)),
                mi.Float(np.full(n, 10000.0, np.float32)),
            ),
            mi.Vector3f(0, 0, -1),
        )
        si = self.scene.ray_intersect(rays)
        z = np.array(si.p.z)
        valid = np.array(si.is_valid())
        return np.where(valid, z, np.nan)


def cell_cover_points(net_path, cell, box=None):

    import xml.etree.ElementTree as ET

    root = ET.parse(gen.open_xml(net_path)).getroot()
    best = {}
    for edge in root.findall("edge"):
        if edge.get("function") in ("walkingarea", "crossing"):
            continue
        for lane in edge.findall("lane"):
            shape = np.array(gen.parse_shape(lane.get("shape", "")))
            if len(shape) < 2:
                continue
            if box and (
                shape[:, 0].max() < box[0]
                or shape[:, 0].min() > box[2]
                or shape[:, 1].max() < box[1]
                or shape[:, 1].min() > box[3]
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
            cx, cy = np.round(pts[:, 0] / cell).astype(int), np.round(
                pts[:, 1] / cell
            ).astype(int)
            dist = np.hypot(pts[:, 0] - cx * cell, pts[:, 1] - cy * cell)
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
    return [v[1] for _, v in sorted(best.items())]


def scene_samples(args, meta):
    ox, oy = meta["origin_x"], meta["origin_y"]
    if getattr(args, "sampling", "tool") == "cell-cover":
        r = args.radius_m + args.cell_size_m
        samples = cell_cover_points(
            args.net, args.cell_size_m, (ox - r, oy - r, ox + r, oy + r)
        )
    else:
        samples = gen.load_lane_points(args.net, args.sample_spacing_m, None)
    keep = [
        s
        for s in samples
        if abs(s["x"] - ox) <= args.radius_m and abs(s["y"] - oy) <= args.radius_m
    ]
    for i, s in enumerate(keep):
        s["sample_id"] = i
    if args.max_points:
        keep = keep[: args.max_points]
    return keep


def make_scene(args, scene_dir):
    import mitsuba as mi
    from sionna.rt import PathSolver, PlanarArray, load_scene

    scene = load_scene(str(scene_dir / "scene.xml"))
    scene.frequency = args.carrier_frequency_hz
    scene.bandwidth = args.bandwidth_hz
    scene.tx_array = PlanarArray(
        num_rows=1, num_cols=1, pattern=args.antenna_pattern, polarization="V"
    )
    scene.rx_array = scene.tx_array
    return mi, scene, PathSolver()


def solver_kwargs(args):
    return dict(
        max_depth=args.max_depth,
        samples_per_src=args.samples_per_src,
        max_num_paths_per_src=args.max_paths_per_src,
        los=True,
        specular_reflection=True,
        diffuse_reflection=False,
        refraction=not args.no_refraction,
        diffraction=args.diffraction,
        edge_diffraction=args.diffraction,
        seed=args.seed,
    )


DEDUP_TAU_S = 0.05e-9


def pair_powers(paths):

    re, im = (np.asarray(t) for t in paths.a)
    pw = (re * re + im * im).sum(axis=(1, 3))
    tau = np.asarray(paths.tau)
    obj = np.asarray(paths.objects).astype(np.int64)
    inter = np.asarray(paths.interactions).astype(np.int64)
    raw = pw.sum(axis=-1)
    dedup = np.zeros_like(raw)
    nrx, ntx, _ = pw.shape
    for t in range(ntx):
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
        dedup[:, t] = np.bincount(
            r[starts], weights=np.maximum.reduceat(p, starts), minlength=nrx
        )
    return raw, dedup


def batched_gains(args, scene_dir, pos):

    from sionna.rt import Receiver, Transmitter

    mi, scene, solver = make_scene(args, scene_dir)
    n = len(pos)
    gains = np.full((n, n), -np.inf)
    raw_gains = np.full((n, n), -np.inf)
    d2 = np.hypot(pos[:, None, 0] - pos[None, :, 0], pos[:, None, 1] - pos[None, :, 1])
    kw = solver_kwargs(args)
    t0 = time.time()
    for i in range(n):
        rx = np.nonzero(d2[i] <= args.max_distance_m)[0]
        rx = rx[rx != i]
        if len(rx) == 0:
            continue
        for k, j in enumerate(rx):
            scene.add(Receiver(name=f"rx{k}", position=mi.Point3f(*map(float, pos[j]))))
        scene.add(Transmitter(name="tx", position=mi.Point3f(*map(float, pos[i]))))
        raw, dedup = pair_powers(solver(scene, **kw))
        with np.errstate(divide="ignore"):
            gains[i, rx] = 10 * np.log10(dedup[:, 0])
            raw_gains[i, rx] = 10 * np.log10(raw[:, 0])
        scene.remove("tx")
        for k in range(len(rx)):
            scene.remove(f"rx{k}")
        if i % 100 == 0:
            print(f"  tx {i + 1}/{n}  {time.time() - t0:.0f}s", flush=True)
    return gains, raw_gains


def write_csv(args, samples, gains, pos, meta, model):
    noise_dbm = gen.noise_floor_dbm(
        args.bandwidth_hz, args.temperature_k, args.noise_figure_db
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    rows = 0
    with args.output.open("w", newline="") as f:
        f.write(f"# cell_size_m={args.cell_size_m}\n")
        f.write("# coordinate_frame=sumo\n")
        f.write(f"# scene_origin_x={meta['origin_x']}\n")
        f.write(f"# scene_origin_y={meta['origin_y']}\n")
        f.write(f"# source_net={args.net}\n")
        f.write(f"# source_scene={args.scene_dir}\n")
        f.write(
            f"# carrier_frequency_hz={args.carrier_frequency_hz} tx_power_dbm={args.tx_power_dbm} "
            f"antenna_height_above_ground_m={args.antenna_height_m} max_depth={args.max_depth} "
            f"refraction={not args.no_refraction} diffraction={args.diffraction} samples_per_src={args.samples_per_src}\n"
        )
        w = csv.DictWriter(
            f,
            fieldnames=[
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
            ],
        )
        w.writeheader()
        same_cell_gain = gen.free_space_gain_db(
            args.same_cell_distance_m, args.carrier_frequency_hz
        )
        for i, tx in enumerate(samples):
            for j, rx in enumerate(samples):
                if i == j:
                    if args.same_cell_distance_m <= 0:
                        continue

                    d, g = args.same_cell_distance_m, same_cell_gain
                else:
                    d = gen.dist((tx["x"], tx["y"]), (rx["x"], rx["y"]))
                    if d > args.max_distance_m:
                        continue
                    g = gains[i, j]
                rss = args.tx_power_dbm + g
                sinr = rss - noise_dbm
                psr = gen.packet_success_probability(
                    rss, args.rx_sensitivity_dbm, args.per_transition_db
                )
                w.writerow(
                    {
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
                        "path_gain_db": f"{g:.6f}" if math.isfinite(g) else "-inf",
                        "rss_dbm": f"{rss:.6f}" if math.isfinite(rss) else "-inf",
                        "sinr_db": f"{sinr:.6f}" if math.isfinite(sinr) else "-inf",
                        "packet_success_probability": f"{psr:.6f}",
                        "channel_model": model,
                        "detail": "same_cell_free_space"
                        if i == j
                        else f"sampling={args.sampling};sample_spacing_m={args.sample_spacing_m};max_distance_m={args.max_distance_m}",
                    }
                )
                rows += 1
    return rows


def verify(args, scene_dir, samples, pos, gains, k):

    from sionna.rt import Receiver, Transmitter

    mi, scene, solver = make_scene(args, scene_dir)
    rng = np.random.default_rng(0)
    out = []
    n = len(samples)
    while len(out) < k:
        i, j = (int(v) for v in rng.integers(n, size=2))
        if (
            i == j
            or gen.dist(
                (samples[i]["x"], samples[i]["y"]), (samples[j]["x"], samples[j]["y"])
            )
            > args.max_distance_m
        ):
            continue
        scene.add(Transmitter(name="vtx", position=mi.Point3f(*map(float, pos[i]))))
        scene.add(Receiver(name="vrx", position=mi.Point3f(*map(float, pos[j]))))
        _, dedup = pair_powers(solver(scene, **solver_kwargs(args)))
        scene.remove("vtx")
        scene.remove("vrx")
        with np.errstate(divide="ignore"):
            out.append((i, j, float(gains[i, j]), float(10 * np.log10(dedup[0, 0]))))
    return out


def build_parser():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene-dir", type=Path, required=True)
    ap.add_argument("--net", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--mode", choices=["sionna", "free-space"], default="sionna")
    ap.add_argument(
        "--radius-m",
        type=float,
        default=370.0,
        help="keep lane samples within this box half-size of the scene origin",
    )
    ap.add_argument(
        "--sampling",
        choices=["tool", "cell-cover"],
        default="cell-cover",
        help="tool: every sample-spacing m along normal lanes (tool behaviour); cell-cover: every cell touched by a lane",
    )
    ap.add_argument("--sample-spacing-m", type=float, default=10.0)
    ap.add_argument("--cell-size-m", type=float, default=10.0)
    ap.add_argument("--max-distance-m", type=float, default=250.0)
    ap.add_argument("--max-points", type=int)
    ap.add_argument("--antenna-height-m", type=float, default=1.5)
    ap.add_argument("--carrier-frequency-hz", type=float, default=5.92e9)
    ap.add_argument("--bandwidth-hz", type=float, default=10e6)
    ap.add_argument("--temperature-k", type=float, default=293.0)
    ap.add_argument("--noise-figure-db", type=float, default=9.0)
    ap.add_argument(
        "--tx-power-dbm",
        type=float,
        default=22.0,
        help="12 dBm + 5 dBi + 5 dBi (Table 4)",
    )
    ap.add_argument("--rx-sensitivity-dbm", type=float, default=-90.0)
    ap.add_argument("--per-transition-db", type=float, default=1.5)
    ap.add_argument("--delivery-threshold", type=float, default=0.5)
    ap.add_argument("--antenna-pattern", default="iso")
    ap.add_argument("--max-depth", type=int, default=1)
    ap.add_argument("--samples-per-src", type=int, default=3_000_000)
    ap.add_argument(
        "--max-paths-per-src",
        type=int,
        default=10_000_000,
        help="candidate-path budget per transmitter, shared by all receivers of a call",
    )
    ap.add_argument("--diffraction", action="store_true")
    ap.add_argument("--no-refraction", action="store_true")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--verify-links", type=int, default=0)
    ap.add_argument(
        "--same-cell-distance-m",
        type=float,
        default=5.0,
        help="free-space distance for sender and receiver in the same cell (0 = omit such rows, as the tool does)",
    )
    ap.add_argument(
        "--gains-npz", type=Path, help="also save positions and the full gain matrix"
    )
    ap.add_argument(
        "--from-npz",
        type=Path,
        help="rewrite the CSV from a saved gain matrix instead of ray tracing",
    )
    return ap


def main():
    args = build_parser().parse_args()

    meta = json.load(open(args.scene_dir / "scene_meta.json"))
    samples = scene_samples(args, meta)
    ox, oy = meta["origin_x"], meta["origin_y"]
    xs = np.array([s["x"] - ox for s in samples])
    ys = np.array([s["y"] - oy for s in samples])
    z = Ground(args.scene_dir).height(xs, ys)
    if np.isnan(z).any():
        print(
            f"dropping {int(np.isnan(z).sum())} samples with no terrain below",
            flush=True,
        )
        keep = ~np.isnan(z)
        samples = [s for s, k in zip(samples, keep) if k]
        xs, ys, z = xs[keep], ys[keep], z[keep]
    pos = np.c_[xs, ys, z + args.antenna_height_m]
    print(f"{len(samples)} lane samples, mode {args.mode}", flush=True)

    t0 = time.time()
    if args.from_npz:
        saved = np.load(args.from_npz)
        if not np.allclose(saved["x"], xs + ox) or not np.allclose(saved["y"], ys + oy):
            raise SystemExit("--from-npz sample positions do not match this sampling")
        gains, raw_gains = saved["gains"], saved["raw_gains"]
        model = "free-space-map" if args.mode == "free-space" else "sionna-rt-map"
    elif args.mode == "free-space":
        d = np.hypot(xs[:, None] - xs[None, :], ys[:, None] - ys[None, :])
        gains = np.vectorize(
            lambda v: gen.free_space_gain_db(v, args.carrier_frequency_hz)
        )(d)
        raw_gains = gains
        model = "free-space-map"
    else:
        gains, raw_gains = batched_gains(args, args.scene_dir, pos)
        model = "sionna-rt-map"
    rows = write_csv(args, samples, gains, pos, meta, model)
    print(f"wrote {rows} links to {args.output} in {time.time() - t0:.0f}s", flush=True)
    if args.gains_npz:
        np.savez_compressed(
            args.gains_npz,
            pos=pos,
            gains=gains,
            raw_gains=raw_gains,
            x=xs + ox,
            y=ys + oy,
            lane=np.array([s["lane_id"] for s in samples]),
        )
    if args.verify_links and args.mode == "sionna":
        res = verify(args, args.scene_dir, samples, pos, gains, args.verify_links)
        diff = np.array(
            [b - p for _, _, b, p in res if math.isfinite(b) and math.isfinite(p)]
        )
        both_inf = sum(
            1 for _, _, b, p in res if not math.isfinite(b) and not math.isfinite(p)
        )
        mism_inf = len(res) - len(diff) - both_inf
        print(
            f"verify {len(res)} links vs single-pair solves: finite {len(diff)}, both -inf {both_inf}, "
            f"inf mismatch {mism_inf}, |diff| max {np.abs(diff).max() if len(diff) else 0:.3f} dB, "
            f"median {np.median(np.abs(diff)) if len(diff) else 0:.3f} dB",
            flush=True,
        )
        with open(args.output.with_suffix(".verify.json"), "w") as fh:
            json.dump(res, fh)


if __name__ == "__main__":
    sys.exit(main())
