#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Build visual artifacts for the Sionna channel-replay integration.

This script intentionally writes all generated files under
``sionna-testing/artifacts`` so the validation outputs are easy to inspect and
easy to delete.
"""

from __future__ import annotations

import csv
import html
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", str(Path(__file__).resolve().parents[1] / "sionna-testing" / "artifacts" / "cache" / "matplotlib"))
os.environ.setdefault("DRJIT_CACHE_DIR", str(Path(__file__).resolve().parents[1] / "sionna-testing" / "artifacts" / "cache" / "drjit"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


from repo_paths import REPO_ROOT, app_executable, display_path, sionna_python, sionna_scenes_dir
ARTIFACT_ROOT = REPO_ROOT / "sionna-testing" / "artifacts"
RUNS_ROOT = ARTIFACT_ROOT / "runs"
PLOTS_ROOT = ARTIFACT_ROOT / "plots"
TABLES_ROOT = ARTIFACT_ROOT / "tables"


def run(cmd: list[str], *, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(cmd))
    subprocess.run(cmd, cwd=REPO_ROOT, check=True, env=env)


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def as_float(row: dict[str, str], key: str, default: float = math.nan) -> float:
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return default


def as_int(row: dict[str, str], key: str) -> int:
    return int(float(row.get(key, "0") or 0))


def latest_run(root: Path, marker: str) -> Path:
    candidates = sorted(p for p in root.glob(f"*{marker}*") if (p / "trajectories.csv").exists())
    if not candidates:
        raise SystemExit(f"No run containing {marker!r} found under {root}")
    return candidates[-1]


def sionna_env() -> dict[str, str]:
    env = os.environ.copy()
    env["MPLCONFIGDIR"] = str(ARTIFACT_ROOT / "cache" / "matplotlib")
    env["DRJIT_CACHE_DIR"] = str(ARTIFACT_ROOT / "cache" / "drjit")
    return env


def generate_inputs() -> tuple[Path, Path, Path, Path]:
    RUNS_ROOT.mkdir(parents=True, exist_ok=True)
    PLOTS_ROOT.mkdir(parents=True, exist_ok=True)
    TABLES_ROOT.mkdir(parents=True, exist_ok=True)

    app = app_executable()

    run([
        str(app),
        "--path", display_path(REPO_ROOT / "experiments" / "configs" / "deterministic.conf"),
        "-t", "1000",
        "--seed", "123",
        "--measurement-noise", "0",
        "--results-root", display_path(RUNS_ROOT),
        "--run-name", "artifact-trajectory-source",
    ])
    trajectory_run = latest_run(RUNS_ROOT, "artifact-trajectory-source")
    trajectories = trajectory_run / "trajectories.csv"

    free_space_csv = TABLES_ROOT / "free_space_channel.csv"
    sionna_los_csv = TABLES_ROOT / "sionna_empty_los_channel.csv"
    sionna_street_csv = TABLES_ROOT / "sionna_street_canyon_channel.csv"

    py = sionna_python()
    generator = REPO_ROOT / "tools" / "generate_sionna_channel_replay.py"

    run([
        str(py), "-B", str(generator),
        "--mode", "free-space",
        "--trajectories", str(trajectories),
        "--output", str(free_space_csv),
        "--interval-ms", "100",
        "--max-distance-m", "150",
    ], env=sionna_env())

    run([
        str(py), "-B", str(generator),
        "--mode", "sionna",
        "--empty-scene",
        "--trajectories", str(trajectories),
        "--output", str(sionna_los_csv),
        "--interval-ms", "100",
        "--max-distance-m", "150",
        "--samples-per-src", "1000",
        "--max-depth", "0",
        "--no-specular-reflection",
        "--no-refraction",
    ], env=sionna_env())

    street_scene = sionna_scenes_dir() / "simple_street_canyon" / "simple_street_canyon.xml"
    run([
        str(py), "-B", str(generator),
        "--mode", "sionna",
        "--scene", str(street_scene),
        "--trajectories", str(trajectories),
        "--output", str(sionna_street_csv),
        "--interval-ms", "200",
        "--max-distance-m", "150",
        "--samples-per-src", "1000",
        "--max-depth", "1",
        "--no-refraction",
    ], env=sionna_env())

    return trajectory_run, free_space_csv, sionna_los_csv, sionna_street_csv


def plot_trajectory(trajectory_run: Path) -> Path:
    rows = read_csv(trajectory_run / "trajectories.csv")
    by_vehicle: dict[int, list[dict[str, str]]] = {}
    for row in rows:
        by_vehicle.setdefault(as_int(row, "vehicle_id"), []).append(row)

    plt.figure(figsize=(8, 5))
    for vid, vrows in sorted(by_vehicle.items()):
        vrows.sort(key=lambda r: as_float(r, "time"))
        xs = [as_float(r, "local_x") for r in vrows]
        ys = [as_float(r, "local_y") for r in vrows]
        plt.plot(xs, ys, marker="o", markersize=2, linewidth=1.8, label=f"vehicle {vid}")
        if xs and ys:
            plt.scatter([xs[0]], [ys[0]], s=60, marker="s")
            plt.text(xs[0], ys[0], f" start {vid}", fontsize=9)
            plt.scatter([xs[-1]], [ys[-1]], s=60, marker="x")
    plt.xlabel("local x (m)")
    plt.ylabel("local y (m)")
    plt.title("Deterministic trajectory used for channel replay generation")
    plt.axis("equal")
    plt.grid(True, alpha=0.25)
    plt.legend()
    out = PLOTS_ROOT / "trajectory_xy.png"
    plt.tight_layout()
    plt.savefig(out, dpi=160)
    plt.close()
    return out


def load_pair_series(path: Path, sender: int = 0, receiver: int = 1) -> list[dict[str, str]]:
    return [
        row for row in read_csv(path)
        if as_int(row, "sender_id") == sender and as_int(row, "receiver_id") == receiver
    ]


def finite_or_nan(values: list[float]) -> list[float]:
    return [v if math.isfinite(v) else math.nan for v in values]


def missing_mask(values: list[float]) -> list[bool]:
    return [not math.isfinite(v) for v in values]


def plot_channel_metrics(free_space_csv: Path, sionna_los_csv: Path, sionna_street_csv: Path) -> Path:
    series = [
        ("Free-space analytic", free_space_csv, "#3366aa"),
        ("Sionna empty-scene LOS", sionna_los_csv, "#228855"),
        ("Sionna street-canyon sample", sionna_street_csv, "#cc6633"),
    ]

    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    for label, path, color in series:
        rows = load_pair_series(path)
        t = [as_float(r, "time") for r in rows]
        distance_values = [as_float(r, "distance_m") for r in rows]
        gain_values = [as_float(r, "path_gain_db") for r in rows]
        rss_values = [as_float(r, "rss_dbm") for r in rows]
        axes[0].plot(t, finite_or_nan(distance_values), label=label, color=color)
        axes[1].plot(t, finite_or_nan(gain_values), label=label, color=color)
        axes[2].plot(t, finite_or_nan(rss_values), label=label, color=color)

        missing_gain_times = [time for time, missing in zip(t, missing_mask(gain_values)) if missing]
        missing_rss_times = [time for time, missing in zip(t, missing_mask(rss_values)) if missing]
        if missing_gain_times:
            axes[1].scatter(
                missing_gain_times,
                [-89.0] * len(missing_gain_times),
                color=color,
                marker="x",
                s=42,
                label=f"{label}: no path",
                zorder=4,
            )
        if missing_rss_times:
            axes[2].scatter(
                missing_rss_times,
                [-66.0] * len(missing_rss_times),
                color=color,
                marker="x",
                s=42,
                label=f"{label}: no path",
                zorder=4,
            )

    axes[0].set_ylabel("distance (m)")
    axes[1].set_ylabel("path gain (dB)")
    axes[2].set_ylabel("RSS (dBm)")
    axes[2].set_xlabel("time (s)")
    axes[1].annotate("x markers indicate Sionna returned no finite path", xy=(0.02, 0.08),
                     xycoords="axes fraction", fontsize=8, color="#555555")
    axes[2].annotate("x markers indicate no received signal for those scene coordinates", xy=(0.02, 0.08),
                     xycoords="axes fraction", fontsize=8, color="#555555")
    for ax in axes:
        ax.grid(True, alpha=0.25)
        ax.legend(fontsize=8)
    fig.suptitle("Channel replay inputs for link 0 -> 1")
    out = PLOTS_ROOT / "channel_metrics.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_delivery_timeline(free_space_csv: Path, sionna_los_csv: Path, sionna_street_csv: Path) -> Path:
    series = [
        ("Free-space", free_space_csv),
        ("Sionna LOS", sionna_los_csv),
        ("Street canyon", sionna_street_csv),
    ]

    fig, ax = plt.subplots(figsize=(8, 3.8))
    yticks = []
    ylabels = []
    for idx, (label, path) in enumerate(series):
        rows = load_pair_series(path)
        times = [as_float(r, "time") for r in rows]
        delivered = [as_int(r, "delivered") for r in rows]
        colors = ["#228855" if d else "#aa3333" for d in delivered]
        ax.scatter(times, [idx] * len(times), c=colors, s=48, edgecolors="white", linewidths=0.5)
        yticks.append(idx)
        ylabels.append(label)
    ax.set_yticks(yticks, ylabels)
    ax.set_xlabel("time (s)")
    ax.set_title("Packet delivery decisions encoded in replay CSVs")
    ax.grid(True, axis="x", alpha=0.25)
    out = PLOTS_ROOT / "delivery_timeline.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def plot_los_diagram(trajectory_run: Path, sionna_los_csv: Path) -> Path:
    rows = read_csv(trajectory_run / "trajectories.csv")
    first_rows: dict[int, dict[str, str]] = {}
    for row in rows:
        first_rows.setdefault(as_int(row, "vehicle_id"), row)
    tx = first_rows[0]
    rx = first_rows[1]
    tx_xy = (as_float(tx, "local_x"), as_float(tx, "local_y"))
    rx_xy = (as_float(rx, "local_x"), as_float(rx, "local_y"))
    link = load_pair_series(sionna_los_csv)[0]

    fig, ax = plt.subplots(figsize=(6.5, 5))
    ax.scatter([tx_xy[0]], [tx_xy[1]], s=120, marker="^", color="#3366aa", label="Tx vehicle 0")
    ax.scatter([rx_xy[0]], [rx_xy[1]], s=120, marker="v", color="#228855", label="Rx vehicle 1")
    ax.plot([tx_xy[0], rx_xy[0]], [tx_xy[1], rx_xy[1]], color="#444444", linestyle="--", linewidth=1.8)
    ax.text((tx_xy[0] + rx_xy[0]) / 2, (tx_xy[1] + rx_xy[1]) / 2,
            f"Sionna LOS\npath gain {as_float(link, 'path_gain_db'):.1f} dB\nRSS {as_float(link, 'rss_dbm'):.1f} dBm",
            fontsize=9, bbox={"boxstyle": "round,pad=0.35", "facecolor": "white", "alpha": 0.9})
    ax.set_xlabel("local x (m)")
    ax.set_ylabel("local y (m)")
    ax.set_title("Empty-scene LOS ray-tracing sanity check")
    ax.axis("equal")
    ax.grid(True, alpha=0.25)
    ax.legend()
    out = PLOTS_ROOT / "sionna_los_diagram.png"
    fig.tight_layout()
    fig.savefig(out, dpi=160)
    plt.close(fig)
    return out


def write_scene_inventory() -> Path:
    rows = []
    for scene_xml in sorted(sionna_scenes_dir().glob("*/*.xml")):
        rows.append({
            "scene": scene_xml.parent.name,
            "xml": str(scene_xml.relative_to(REPO_ROOT)),
        })
    out = TABLES_ROOT / "sionna_scene_inventory.csv"
    with out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["scene", "xml"])
        writer.writeheader()
        writer.writerows(rows)
    return out


def copy_existing_scene_preview() -> Path | None:
    src = REPO_ROOT / "sionna-testing" / "scene.png"
    if not src.exists():
        return None
    dst = PLOTS_ROOT / "existing_scene_preview.png"
    shutil.copyfile(src, dst)
    return dst


def write_report(paths: dict[str, Path | None], trajectory_run: Path) -> Path:
    def img(path: Path | None, alt: str) -> str:
        if path is None:
            return ""
        rel = path.relative_to(ARTIFACT_ROOT)
        return f'<figure><img src="{html.escape(str(rel))}" alt="{html.escape(alt)}"><figcaption>{html.escape(alt)}</figcaption></figure>'

    channel_rows = read_csv(TABLES_ROOT / "sionna_empty_los_channel.csv")
    delivered = sum(as_int(r, "delivered") for r in channel_rows)
    total = len(channel_rows)

    body = f"""<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>Sionna Channel Integration Artifacts</title>
  <style>
    body {{ font-family: Arial, sans-serif; margin: 28px; color: #222; }}
    h1, h2 {{ margin-bottom: 0.25rem; }}
    .grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(360px, 1fr)); gap: 18px; }}
    figure {{ margin: 0; border: 1px solid #ddd; padding: 10px; background: #fafafa; }}
    img {{ max-width: 100%; height: auto; display: block; }}
    figcaption {{ font-size: 13px; color: #555; margin-top: 8px; }}
    code {{ background: #f3f3f3; padding: 2px 4px; }}
    table {{ border-collapse: collapse; margin-top: 12px; }}
    th, td {{ border: 1px solid #ddd; padding: 7px 9px; text-align: left; }}
  </style>
</head>
<body>
  <h1>Sionna Channel Integration Artifacts</h1>
  <p>This report was generated from a short deterministic C++ run and the replay CSVs consumed by <code>--channel-model replay</code>.</p>

  <h2>Generated Inputs</h2>
  <table>
    <tr><th>Item</th><th>Path</th></tr>
    <tr><td>Trajectory run</td><td><code>{html.escape(str(trajectory_run.relative_to(REPO_ROOT)))}</code></td></tr>
    <tr><td>Free-space replay CSV</td><td><code>{html.escape(str((TABLES_ROOT / "free_space_channel.csv").relative_to(REPO_ROOT)))}</code></td></tr>
    <tr><td>Sionna empty-scene LOS replay CSV</td><td><code>{html.escape(str((TABLES_ROOT / "sionna_empty_los_channel.csv").relative_to(REPO_ROOT)))}</code></td></tr>
    <tr><td>Sionna street-canyon sample CSV</td><td><code>{html.escape(str((TABLES_ROOT / "sionna_street_canyon_channel.csv").relative_to(REPO_ROOT)))}</code></td></tr>
    <tr><td>Sionna scene inventory</td><td><code>{html.escape(str((TABLES_ROOT / "sionna_scene_inventory.csv").relative_to(REPO_ROOT)))}</code></td></tr>
  </table>

  <h2>What To Look For</h2>
  <p>The empty-scene Sionna check is a positive LOS sanity test: {delivered} of {total} generated ordered-link rows were marked delivered. The street-canyon sample is included to show that scene coordinates matter; arbitrary simulator coordinates can produce no valid paths until the SUMO/scene coordinate mapping is calibrated.</p>

  <div class="grid">
    {img(paths["trajectory"], "Vehicle trajectories used as channel-query input")}
    {img(paths["metrics"], "Distance, path gain, and RSS from generated channel replay CSVs")}
    {img(paths["timeline"], "Delivery decisions encoded in replay CSVs")}
    {img(paths["los"], "Empty-scene Sionna LOS sanity-check diagram")}
    {img(paths["scene_preview"], "Existing rendered Sionna scene preview from sionna-testing/scene.png")}
  </div>
</body>
</html>
"""
    out = ARTIFACT_ROOT / "index.html"
    out.write_text(body)
    return out


def main() -> None:
    trajectory_run, free_space_csv, sionna_los_csv, sionna_street_csv = generate_inputs()
    write_scene_inventory()
    paths: dict[str, Path | None] = {
        "trajectory": plot_trajectory(trajectory_run),
        "metrics": plot_channel_metrics(free_space_csv, sionna_los_csv, sionna_street_csv),
        "timeline": plot_delivery_timeline(free_space_csv, sionna_los_csv, sionna_street_csv),
        "los": plot_los_diagram(trajectory_run, sionna_los_csv),
        "scene_preview": copy_existing_scene_preview(),
    }
    report = write_report(paths, trajectory_run)
    print(f"Wrote report: {report}")


if __name__ == "__main__":
    main()
