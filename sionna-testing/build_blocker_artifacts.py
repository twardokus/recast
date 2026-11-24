#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Build a Sionna LOS-blockage validation case.

The test creates a simple metal wall at x=10 m. Vehicle 0 is fixed at the
origin and vehicle 1 moves vertically at x=20 m, so the direct LOS segment is
blocked only while vehicle 1 is near the middle of the run.
"""

from __future__ import annotations

import csv
import html
import math
import os
import subprocess
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", str(Path(__file__).resolve().parents[1] / "sionna-testing" / "blocker-artifacts" / "cache" / "matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


from repo_paths import REPO_ROOT, sionna_python
ROOT = REPO_ROOT / "sionna-testing" / "blocker-artifacts"
SCENE_DIR = ROOT / "scene"
MESH_DIR = SCENE_DIR / "meshes"
TABLE_DIR = ROOT / "tables"
PLOT_DIR = ROOT / "plots"


def run(cmd: list[str], *, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(cmd))
    subprocess.run(cmd, cwd=REPO_ROOT, check=True, env=env)


def sionna_env() -> dict[str, str]:
    env = os.environ.copy()
    env["MPLCONFIGDIR"] = str(ROOT / "cache" / "matplotlib")
    env["DRJIT_CACHE_DIR"] = str(ROOT / "cache" / "drjit")
    return env


def write_wall_ply(path: Path) -> None:
    # Rectangular slab: x in [9.75, 10.25], y in [-3, 3], z in [0, 4].
    vertices = [
        (9.75, -3.0, 0.0), (10.25, -3.0, 0.0), (10.25, 3.0, 0.0), (9.75, 3.0, 0.0),
        (9.75, -3.0, 4.0), (10.25, -3.0, 4.0), (10.25, 3.0, 4.0), (9.75, 3.0, 4.0),
    ]
    faces = [
        (0, 1, 2), (0, 2, 3),
        (4, 7, 6), (4, 6, 5),
        (0, 4, 5), (0, 5, 1),
        (1, 5, 6), (1, 6, 2),
        (2, 6, 7), (2, 7, 3),
        (3, 7, 4), (3, 4, 0),
    ]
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
    lines.extend(f"{x} {y} {z}" for x, y, z in vertices)
    lines.extend("3 " + " ".join(str(i) for i in face) for face in faces)
    path.write_text("\n".join(lines) + "\n")


def write_scene() -> Path:
    SCENE_DIR.mkdir(parents=True, exist_ok=True)
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    write_wall_ply(MESH_DIR / "los_blocker_wall.ply")
    scene = """<scene version="2.1.0">
    <bsdf type="itu-radio-material" id="blocker-metal">
        <string name="type" value="metal"/>
        <float name="thickness" value="0.5"/>
    </bsdf>

    <shape type="ply" id="los-blocker-wall">
        <string name="filename" value="meshes/los_blocker_wall.ply"/>
        <boolean name="face_normals" value="true"/>
        <ref id="blocker-metal" name="bsdf"/>
    </shape>
</scene>
"""
    out = SCENE_DIR / "los_blocker_scene.xml"
    out.write_text(scene)
    return out


def write_trajectory() -> Path:
    TABLE_DIR.mkdir(parents=True, exist_ok=True)
    out = TABLE_DIR / "blocker_trajectory.csv"
    fieldnames = [
        "time", "vehicle_id", "latitude", "longitude", "sim_x", "sim_y", "edge_id", "lane_id",
        "lane_index", "lane_pos", "local_x", "local_y", "speed", "heading", "true_vx", "true_vy",
        "est_x", "est_y", "est_vx", "est_vy", "updated",
    ]
    rows = []
    steps = 41
    for i in range(steps):
        t = i * 0.25
        y = -12.0 + 24.0 * i / (steps - 1)
        rows.append({
            "time": f"{t:.2f}", "vehicle_id": 0, "latitude": 0, "longitude": 0,
            "sim_x": 0, "sim_y": 0, "edge_id": "", "lane_id": "", "lane_index": -1, "lane_pos": 0,
            "local_x": 0.0, "local_y": 0.0, "speed": 0, "heading": 0,
            "true_vx": 0, "true_vy": 0, "est_x": 0, "est_y": 0, "est_vx": 0, "est_vy": 0, "updated": 1,
        })
        rows.append({
            "time": f"{t:.2f}", "vehicle_id": 1, "latitude": 0, "longitude": 0,
            "sim_x": 20.0, "sim_y": y, "edge_id": "", "lane_id": "", "lane_index": -1, "lane_pos": 0,
            "local_x": 20.0, "local_y": y, "speed": 2.4, "heading": 0,
            "true_vx": 0, "true_vy": 2.4, "est_x": 20.0, "est_y": y, "est_vx": 0, "est_vy": 2.4, "updated": 1,
        })
    with out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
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


def generate_channel(scene: Path, trajectory: Path) -> Path:
    out = TABLE_DIR / "sionna_los_blocker_channel.csv"
    py = sionna_python()
    generator = REPO_ROOT / "tools" / "generate_sionna_channel_replay.py"
    run([
        str(py), "-B", str(generator),
        "--mode", "sionna",
        "--scene", str(scene),
        "--trajectories", str(trajectory),
        "--output", str(out),
        "--coordinate-source", "local",
        "--interval-ms", "250",
        "--max-distance-m", "50",
        "--samples-per-src", "1000",
        "--max-depth", "0",
        "--no-specular-reflection",
        "--no-refraction",
    ], env=sionna_env())
    return out


def plot_geometry(channel_csv: Path) -> Path:
    PLOT_DIR.mkdir(parents=True, exist_ok=True)
    rows = [r for r in read_csv(channel_csv) if as_int(r, "sender_id") == 0 and as_int(r, "receiver_id") == 1]
    times = [as_float(r, "time") for r in rows]
    rx_y = [-12.0 + 24.0 * t / 10.0 for t in times]
    delivered = [as_int(r, "delivered") for r in rows]

    fig, ax = plt.subplots(figsize=(7.5, 5.5))
    ax.scatter([0], [0], marker="^", s=130, color="#3366aa", label="Tx vehicle 0")
    for y, d in zip(rx_y, delivered):
        ax.scatter([20], [y], marker="v", s=65, color="#228855" if d else "#aa3333")
        ax.plot([0, 20], [0, y], color="#228855" if d else "#aa3333", alpha=0.25, linewidth=1)
    ax.add_patch(plt.Rectangle((9.75, -3.0), 0.5, 6.0, color="#555555", alpha=0.85, label="metal wall"))
    ax.axhspan(-6, 6, color="#aa3333", alpha=0.08, label="expected blocked receiver-y band")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("LOS blocker geometry: receiver crosses behind wall")
    ax.axis("equal")
    ax.grid(True, alpha=0.25)
    ax.legend(loc="upper right")
    out = PLOT_DIR / "blocker_geometry.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_channel(channel_csv: Path) -> Path:
    rows = [r for r in read_csv(channel_csv) if as_int(r, "sender_id") == 0 and as_int(r, "receiver_id") == 1]
    t = [as_float(r, "time") for r in rows]
    delivered = [as_int(r, "delivered") for r in rows]
    gain = [as_float(r, "path_gain_db") for r in rows]
    rss = [as_float(r, "rss_dbm") for r in rows]

    def finite_or_nan(values: list[float]) -> list[float]:
        return [v if math.isfinite(v) else math.nan for v in values]

    blocked_times = [time for time, value in zip(t, gain) if not math.isfinite(value)]
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].step(t, delivered, where="mid", color="#333333")
    axes[0].set_yticks([0, 1], ["blocked", "delivered"])
    axes[0].set_ylabel("delivery")
    axes[1].plot(t, finite_or_nan(gain), color="#228855", label="finite Sionna LOS")
    axes[1].scatter(blocked_times, [-90.0] * len(blocked_times), color="#aa3333", marker="x", label="blocked/no path")
    axes[1].set_ylabel("path gain (dB)")
    axes[1].legend()
    axes[2].plot(t, finite_or_nan(rss), color="#228855", label="finite Sionna RSS")
    axes[2].scatter(blocked_times, [-67.0] * len(blocked_times), color="#aa3333", marker="x", label="blocked/no RSS")
    axes[2].set_ylabel("RSS (dBm)")
    axes[2].set_xlabel("time (s)")
    axes[2].legend()
    for ax in axes:
        ax.grid(True, alpha=0.25)
        ax.axvspan(2.5, 7.5, color="#aa3333", alpha=0.06)
    fig.suptitle("Sionna LOS channel with temporary obstacle blockage")
    out = PLOT_DIR / "blocker_channel_metrics.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def write_report(scene: Path, trajectory: Path, channel: Path, geometry_plot: Path, channel_plot: Path) -> Path:
    rows = [r for r in read_csv(channel) if as_int(r, "sender_id") == 0 and as_int(r, "receiver_id") == 1]
    delivered = sum(as_int(r, "delivered") for r in rows)
    blocked = len(rows) - delivered
    body = f"""<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>Sionna Temporary LOS Blocker Test</title>
  <style>
    body {{ font-family: Arial, sans-serif; margin: 28px; color: #222; }}
    figure {{ border: 1px solid #ddd; padding: 10px; background: #fafafa; max-width: 960px; }}
    img {{ max-width: 100%; height: auto; }}
    code {{ background: #f3f3f3; padding: 2px 4px; }}
  </style>
</head>
<body>
  <h1>Sionna Temporary LOS Blocker Test</h1>
  <p>A metal wall blocks the direct line of sight only when the receiver passes behind the middle of the wall.</p>
  <p>For link 0 -> 1, Sionna produced {delivered} delivered samples and {blocked} blocked/no-path samples.</p>
  <ul>
    <li>Scene: <code>{html.escape(str(scene.relative_to(REPO_ROOT)))}</code></li>
    <li>Trajectory: <code>{html.escape(str(trajectory.relative_to(REPO_ROOT)))}</code></li>
    <li>Channel CSV: <code>{html.escape(str(channel.relative_to(REPO_ROOT)))}</code></li>
  </ul>
  <figure><img src="{html.escape(str(geometry_plot.relative_to(ROOT)))}" alt="Blocker geometry"><figcaption>Geometry: green links are delivered, red links are blocked.</figcaption></figure>
  <figure><img src="{html.escape(str(channel_plot.relative_to(ROOT)))}" alt="Blocker channel metrics"><figcaption>Channel response: finite LOS before/after obstacle, no path while blocked.</figcaption></figure>
</body>
</html>
"""
    out = ROOT / "index.html"
    out.write_text(body)
    return out


def main() -> None:
    ROOT.mkdir(parents=True, exist_ok=True)
    scene = write_scene()
    trajectory = write_trajectory()
    channel = generate_channel(scene, trajectory)
    geometry_plot = plot_geometry(channel)
    channel_plot = plot_channel(channel)
    report = write_report(scene, trajectory, channel, geometry_plot, channel_plot)
    print(f"Wrote report: {report}")


if __name__ == "__main__":
    main()
