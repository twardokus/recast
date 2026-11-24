# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Usage: python rt_selfcheck.py <scene_dir> <osm.net.xml.gz> <out_dir> [--name junction_a]

M2 self-check of an exported scene: radio maps (RSS at terrain + 1.5 m) for a few transmitters, LOS pairs at
about 20 m and 50 m against FSPL, and a building-blocked pair, all with the channel-map physics (5.92 GHz, 22 dBm
effective, max_depth 1, refraction on, duplicate ground reflections merged).
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import channel_map as cm

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection


def read_ply(path):
    data = open(path, "rb").read()
    h = data.index(b"end_header\n") + len(b"end_header\n")
    head = data[:h].decode()
    nv = int(head.split("element vertex ")[1].split()[0])
    nf = int(head.split("element face ")[1].split()[0])
    v = np.frombuffer(data, np.float32, nv * 3, h).reshape(-1, 3)
    f = np.frombuffer(data, np.dtype([("n", "u1"), ("i", "<i4", 3)]), nf, h + nv * 12)[
        "i"
    ]
    return v, f


def roof_polys(scene_dir):
    polys = []
    for p in sorted((scene_dir / "meshes").glob("buildings_*.ply")):
        v, f = read_ply(p)
        tri = v[f]
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nz = nrm[:, 2] / (np.linalg.norm(nrm, axis=1) + 1e-12)
        polys += [t[:, :2] for t in tri[nz > 0.9]]
    return polys


def geometry_checks(scene_dir, net):

    from pyproj import Proj
    from scipy.spatial import cKDTree
    from plot_birdseye import load_net, unity_to_sumo

    meta = json.load(open(scene_dir / "scene_meta.json"))
    proj_str, offset, *_ = load_net(net)
    proj = Proj(proj_str)
    utm_err = max(
        float(np.hypot(*(np.array(proj(lo, la)) - np.array([e, n]))))
        for la, lo, e, n in meta["utm_checks"]
    )
    site = json.load(open(scene_dir.parent / "unity_site.json"))
    ref = {}
    for b in site["buildings"]:
        v = np.array(b["v"]).reshape(-1, 3)
        sx, sy = unity_to_sumo(site["frame"], proj, offset, v[:, 0], v[:, 2])
        ref[b["id"]] = (sx.mean() - meta["origin_x"], sy.mean() - meta["origin_y"])
    cen_err = max(
        float(np.hypot(b["cx"] - ref[b["id"]][0], b["cy"] - ref[b["id"]][1]))
        for b in meta["buildings"]
    )
    cents = np.array([[b["cx"], b["cy"]] for b in meta["buildings"]])
    tree = cKDTree(cents)
    roof_up = wall_out = roof_n = wall_n = 0
    for p in sorted((scene_dir / "meshes").glob("buildings_*.ply")):
        v, f = read_ply(p)
        tri = v[f]
        nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
        c = tri.mean(axis=1)
        roof = np.abs(nrm[:, 2]) > 0.9
        wall = np.abs(nrm[:, 2]) < 0.1
        roof_n += roof.sum()
        roof_up += (nrm[roof, 2] > 0).sum()
        _, k = tree.query(c[wall, :2])
        out = ((c[wall, :2] - cents[k]) * nrm[wall, :2]).sum(axis=1) > 0
        wall_n += wall.sum()
        wall_out += out.sum()
    gv, gf = read_ply(scene_dir / "meshes" / "ground.ply")
    gt = gv[gf]
    gn = np.cross(gt[:, 1] - gt[:, 0], gt[:, 2] - gt[:, 0])
    res = {
        "utm_vs_pyproj_max_m": utm_err,
        "building_centroid_vs_python_max_m": cen_err,
        "roof_faces_up_frac": float(roof_up / max(roof_n, 1)),
        "wall_faces_outward_frac": float(wall_out / max(wall_n, 1)),
        "ground_faces_up_frac": float((gn[:, 2] > 0).mean()),
        "ground_triangles": int(len(gf)),
    }
    print(res, flush=True)
    return res


def fspl_db(d, f_hz):
    return 20 * np.log10(d) + 20 * np.log10(f_hz / 1e9) + 32.45


def solve_pair(args, scene, solver, mi, tx, rx, **kw):
    from sionna.rt import Receiver, Transmitter

    scene.add(Transmitter(name="ctx", position=mi.Point3f(*map(float, tx))))
    scene.add(Receiver(name="crx", position=mi.Point3f(*map(float, rx))))
    opts = cm.solver_kwargs(args)
    opts.update(kw)
    _, dedup = cm.pair_powers(solver(scene, **opts))
    scene.remove("ctx")
    scene.remove("crx")
    return 10 * np.log10(dedup[0, 0]) if dedup[0, 0] > 0 else -np.inf


def segment_blocked(mi_scene, mi, a, b):
    d = np.asarray(b) - np.asarray(a)
    L = float(np.linalg.norm(d))
    ray = mi.Ray3f(mi.Point3f(*map(float, a)), mi.Vector3f(*map(float, d / L)))
    ray.maxt = L * 0.999
    return bool(np.asarray(mi_scene.ray_test(ray)).any())


def segments_blocked(mi_scene, mi, a, B):

    d = B - np.asarray(a)[None, :]
    L = np.linalg.norm(d, axis=1)
    u = d / L[:, None]
    f = lambda v: mi.Float(np.ascontiguousarray(v, np.float32))
    ray = mi.Ray3f(
        mi.Point3f(
            f(np.full(len(B), a[0])), f(np.full(len(B), a[1])), f(np.full(len(B), a[2]))
        ),
        mi.Vector3f(f(u[:, 0]), f(u[:, 1]), f(u[:, 2])),
    )
    ray.maxt = f(L * 0.999)
    return np.asarray(mi_scene.ray_test(ray)).astype(bool)


def buildings_scene(mi, scene_dir):
    return mi.load_dict(
        {
            "type": "scene",
            **{
                p.stem: {"type": "ply", "filename": str(p)}
                for p in sorted((scene_dir / "meshes").glob("buildings_*.ply"))
            },
        }
    )


def grid_radio_map(
    args,
    scene_dir,
    tx_xy,
    half=200.0,
    step=5.0,
    mi_scene_solver=None,
    extra_solver_kwargs=None,
):

    from sionna.rt import Receiver, Transmitter

    mi, scene, solver = mi_scene_solver or cm.make_scene(args, scene_dir)
    g = cm.Ground(scene_dir)
    bld = buildings_scene(mi, scene_dir)
    tz = g.height([tx_xy[0]], [tx_xy[1]])[0] + args.antenna_height_m
    txp = np.array([tx_xy[0], tx_xy[1], tz])
    ax = np.arange(-half, half + 0.1, step)
    X, Y = np.meshgrid(ax + tx_xy[0], ax + tx_xy[1])
    Z = g.height(X.ravel(), Y.ravel())
    f = lambda v: mi.Float(np.ascontiguousarray(v, np.float32))
    down = mi.Ray3f(
        mi.Point3f(f(X.ravel()), f(Y.ravel()), f(np.full(X.size, 5000.0))),
        mi.Vector3f(0, 0, -1),
    )
    inside = np.asarray(bld.ray_test(down)).astype(bool) | ~np.isfinite(Z)
    pts = np.c_[X.ravel(), Y.ravel(), Z + args.antenna_height_m]
    idx = np.nonzero(~inside)[0]
    cls = np.zeros(X.size, int)
    bb = segments_blocked(bld, mi, txp, pts[idx])
    bt = segments_blocked(scene.mi_scene, mi, txp, pts[idx]) & ~bb
    cls[idx] = np.where(bb, 2, np.where(bt, 3, 1))
    rss = np.full(X.size, np.nan)
    kw = cm.solver_kwargs(args)
    kw.update(extra_solver_kwargs or {})
    scene.add(Transmitter(name="gtx", position=mi.Point3f(*map(float, txp))))
    for c in range(0, len(idx), 250):
        sub = idx[c : c + 250]
        for k, i in enumerate(sub):
            scene.add(
                Receiver(name=f"grx{k}", position=mi.Point3f(*map(float, pts[i])))
            )
        _, dd = cm.pair_powers(solver(scene, **kw))
        with np.errstate(divide="ignore"):
            rss[sub] = args.tx_power_dbm + 10 * np.log10(dd[:, 0])
        for k in range(len(sub)):
            scene.remove(f"grx{k}")
    scene.remove("gtx")
    return X, Y, rss.reshape(X.shape), cls.reshape(X.shape), txp


def plot_radio_map(
    path, X, Y, rss, cls, roofs, txp, title=None, diff=False, vmin=-110, vmax=-40
):
    fig, ax = plt.subplots(figsize=(7.6, 6.4))
    if diff:
        data = np.where(cls == 0, np.nan, rss)
        im = ax.pcolormesh(
            X, Y, data, cmap="RdBu_r", vmin=vmin, vmax=vmax, shading="nearest"
        )
        label = "RSS change vs baseline (dB)"
    else:
        data = np.where(cls == 0, np.nan, np.where(np.isfinite(rss), rss, vmin - 1))
        im = ax.pcolormesh(
            X, Y, data, cmap="viridis", vmin=vmin, vmax=vmax, shading="nearest"
        )
        label = "RSS at 1.5 m above ground (dBm)"
    ax.add_collection(
        PolyCollection(roofs, facecolors="#bbbbbb", edgecolors="black", linewidths=0.3)
    )
    ax.plot(*txp[:2], marker="*", color="red", ms=13, mec="black")
    ax.set_xlim(X.min(), X.max())
    ax.set_ylim(Y.min(), Y.max())
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    if title:
        ax.set_title(title, fontsize=10)
    fig.colorbar(im, ax=ax, label=label)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def first_hit(scene, buildings, mi, a, b):

    if segment_blocked(buildings, mi, a, b):
        return "buildings"
    if segment_blocked(scene.mi_scene, mi, a, b):
        return "terrain"
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scene_dir", type=Path)
    ap.add_argument("net", type=Path)
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("--name", default="scene")
    a = ap.parse_args()
    args = cm.build_parser().parse_args(
        ["--scene-dir", str(a.scene_dir), "--net", str(a.net), "--output", "unused.csv"]
    )
    a.out_dir.mkdir(parents=True, exist_ok=True)

    meta = json.load(open(a.scene_dir / "scene_meta.json"))
    samples = cm.scene_samples(args, meta)
    xs = np.array([s["x"] - meta["origin_x"] for s in samples])
    ys = np.array([s["y"] - meta["origin_y"] for s in samples])
    ground = cm.Ground(a.scene_dir)
    z = ground.height(xs, ys)
    ok = ~np.isnan(z)
    xs, ys, z = xs[ok], ys[ok], z[ok]
    pos = np.c_[xs, ys, z + args.antenna_height_m]
    mi, scene, solver = cm.make_scene(args, a.scene_dir)
    buildings = mi.load_dict(
        {
            "type": "scene",
            **{
                p.stem: {"type": "ply", "filename": str(p)}
                for p in sorted((a.scene_dir / "meshes").glob("buildings_*.ply"))
            },
        }
    )
    report = {
        "scene": str(a.scene_dir),
        "geometry": geometry_checks(a.scene_dir, a.net),
    }

    d2 = np.hypot(xs[:, None] - xs[None, :], ys[:, None] - ys[None, :])
    rng = np.random.default_rng(1)
    checks = []
    for target in (20.0, 50.0):
        cand = np.argwhere(np.abs(d2 - target) < 2.0)
        rng.shuffle(cand)
        for i, j in cand[:400]:
            if first_hit(scene, buildings, mi, pos[i], pos[j]) is None:
                d = float(np.linalg.norm(pos[i] - pos[j]))
                full = solve_pair(args, scene, solver, mi, pos[i], pos[j])
                los = solve_pair(
                    args,
                    scene,
                    solver,
                    mi,
                    pos[i],
                    pos[j],
                    specular_reflection=False,
                    refraction=False,
                )
                checks.append(
                    {
                        "kind": f"LOS ~{target:.0f} m",
                        "d_m": d,
                        "fs_rss_dbm": args.tx_power_dbm
                        - fspl_db(d, args.carrier_frequency_hz),
                        "rt_rss_dbm": args.tx_power_dbm + full,
                        "rt_los_only_rss_dbm": args.tx_power_dbm + los,
                        "tx": pos[i].tolist(),
                        "rx": pos[j].tolist(),
                    }
                )
                break
    cand = np.argwhere((d2 > 40) & (d2 < 120))
    rng.shuffle(cand)
    for i, j in cand[:3000]:
        if first_hit(scene, buildings, mi, pos[i], pos[j]) == "buildings":
            d = float(np.linalg.norm(pos[i] - pos[j]))
            full = solve_pair(args, scene, solver, mi, pos[i], pos[j])
            dif = solve_pair(
                args,
                scene,
                solver,
                mi,
                pos[i],
                pos[j],
                diffraction=True,
                edge_diffraction=True,
            )
            checks.append(
                {
                    "kind": "building-blocked",
                    "d_m": d,
                    "fs_rss_dbm": args.tx_power_dbm
                    - fspl_db(d, args.carrier_frequency_hz),
                    "rt_rss_dbm": args.tx_power_dbm + full,
                    "rt_with_diffraction_rss_dbm": args.tx_power_dbm + dif,
                    "tx": pos[i].tolist(),
                    "rx": pos[j].tolist(),
                }
            )
            break
    for c in checks:
        c["rt_minus_fs_db"] = c["rt_rss_dbm"] - c["fs_rss_dbm"]
        print(
            {
                k: (round(v, 2) if isinstance(v, float) else v)
                for k, v in c.items()
                if k not in ("tx", "rx")
            },
            flush=True,
        )
    report["pair_checks"] = checks

    roofs = roof_polys(a.scene_dir)
    j0 = int(np.argmin(np.hypot(xs, ys)))
    far = np.argsort(np.abs(np.hypot(xs, ys) - 70))[:50]
    j1 = int(far[0])
    j2 = int(next(k for k in far if np.hypot(xs[k] - xs[j1], ys[k] - ys[j1]) > 80))
    report["radio_maps"] = []
    for tag, j in (("junction", j0), ("approach1", j1), ("approach2", j2)):
        X, Y, rss, cls, txp = grid_radio_map(
            args, a.scene_dir, pos[j][:2], mi_scene_solver=(mi, scene, solver)
        )
        out = a.out_dir / f"{a.name}_radiomap_{tag}.png"
        plot_radio_map(out, X, Y, rss, cls, roofs, txp)
        dark = (cls > 0) & ~(rss > -110)
        rec = {
            "tx": tag,
            "tx_xy": txp[:2].tolist(),
            "png": str(out),
            "receivers": int((cls > 0).sum()),
            "dark": int(dark.sum()),
            "dark_building_blocked": int((dark & (cls == 2)).sum()),
            "dark_terrain_blocked": int((dark & (cls == 3)).sum()),
            "dark_with_clear_los": int((dark & (cls == 1)).sum()),
            "clear_los_rss_minus_fs_db_p5_p50_p95": None,
        }
        clear = (cls == 1) & np.isfinite(rss)
        if clear.any():
            d3 = np.sqrt((X - txp[0]) ** 2 + (Y - txp[1]) ** 2 + 0.0)[clear]
            ex = rss[clear] - (
                args.tx_power_dbm
                - fspl_db(np.maximum(d3, 1.0), args.carrier_frequency_hz)
            )
            rec["clear_los_rss_minus_fs_db_p5_p50_p95"] = (
                np.percentile(ex[d3 > 5], [5, 50, 95]).round(2).tolist()
            )
        report["radio_maps"].append(rec)
        print({k: v for k, v in rec.items() if k != "png"}, flush=True)
    json.dump(
        report,
        open(a.out_dir / f"{a.name}_selfcheck.json", "w"),
        indent=1,
        default=float,
    )


if __name__ == "__main__":
    main()
