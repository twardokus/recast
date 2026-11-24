#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Build a Unity-recording demo package for a mined responsive scenario.

Writes replay JSONs for the Unity project (DT/), which is not included in this repository.
"""

from __future__ import annotations

import argparse
import csv
import html
import importlib.util
import json
import math
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ANALYSIS_DIR = REPO_ROOT / "results" / "mined-conflict-set-broad" / "aggregate-analysis-no-jamming"
DEFAULT_OUTPUT_DIR = REPO_ROOT / "results" / "unity-responsive-demo"
CRITICAL_TCA_S = 4.0
CRITICAL_DCA_M = 8.0


def load_export_module():
    module_path = Path(__file__).with_name("export_unity_replay.py")
    spec = importlib.util.spec_from_file_location("export_unity_replay", module_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load {module_path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def parse_float(value: object, default: float = math.nan) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def resolve_path(value: str) -> Path:
    path = Path(value)
    if not path.is_absolute():
        path = REPO_ROOT / path
    return path


def load_scenario(analysis_dir: Path, scenario: str) -> tuple[dict[str, str], dict[str, str]]:
    scenario = scenario.upper()
    meta_rows = read_csv(analysis_dir / "scenario_metadata.csv")
    effect_rows = read_csv(analysis_dir / "scenario_effects_plot_data.csv")
    meta = next((row for row in meta_rows if row.get("scenario", "").upper() == scenario), None)
    effects = next((row for row in effect_rows if row.get("scenario", "").upper() == scenario), None)
    if meta is None:
        raise SystemExit(f"Scenario {scenario} was not found in {analysis_dir / 'scenario_metadata.csv'}")
    if effects is None:
        raise SystemExit(f"Scenario {scenario} was not found in {analysis_dir / 'scenario_effects_plot_data.csv'}")
    return meta, effects


def export_replay_json(run_dir: Path, output: Path, name: str, exporter, args: argparse.Namespace) -> dict:
    rows = exporter.load_trajectories(run_dir)
    if not rows:
        raise SystemExit(f"No trajectory rows found in {run_dir / 'trajectories.csv'}")

    synthesized_geo = False
    center_override = None
    if args.coordinate_source == "sumo":
        rows, synthesized_geo = exporter.synthesize_geo_from_sumo_projection(
            rows,
            exporter.discover_sumo_projection(run_dir),
            args.vehicle_lateral_offset_m,
        )
        if synthesized_geo:
            center_override = exporter.local_origin_geo(rows)
    if not synthesized_geo and args.coordinate_source in {"sumo", "local"}:
        rows, synthesized_geo = exporter.synthesize_geo_from_local(rows)
        center_override = exporter.local_origin_geo(rows)
    rows = exporter.resample_trajectories(rows, args.resample_interval_ms)
    control_events = exporter.load_control_events(run_dir)
    frames = exporter.build_frames(
        rows,
        control_events,
        name,
        args.ego_id,
        args.conflict_id,
        args.conflict_line_distance,
        args.max_frames,
    )
    payload = {
        "schema": "cvdt.unity-replay.v1",
        "name": name,
        "sourceRun": str(run_dir),
        "frameCount": len(frames),
        "sourceStartTimeSeconds": rows[0]["time"],
        "coordinateSource": args.coordinate_source if synthesized_geo else "logged",
        "vehicleLateralOffsetMeters": args.vehicle_lateral_offset_m if synthesized_geo else 0.0,
        "startTimeMs": frames[0]["time"] if frames else "0ms",
        "map": exporter.build_map_metadata(rows, center_override),
        "frames": frames,
    }
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(payload, indent=2))
    return payload


def focal_safety_rows(run_dir: Path) -> list[dict[str, float]]:
    rows = []
    for row in read_csv(run_dir / "safety_events.csv"):
        if {row.get("ego_id"), row.get("other_id")} != {"0", "1"}:
            continue
        time = parse_float(row.get("time"))
        tca = parse_float(row.get("tca_s"))
        dca = parse_float(row.get("dca_m"))
        distance = parse_float(row.get("distance_m"))
        if not math.isfinite(time):
            continue
        rows.append({"time": time, "tca": tca, "dca": dca, "distance": distance})
    rows.sort(key=lambda r: r["time"])
    return rows


def critical_rows(rows: list[dict[str, float]]) -> list[dict[str, float]]:
    return [
        row for row in rows
        if math.isfinite(row["tca"])
        and math.isfinite(row["dca"])
        and 0.0 < row["tca"] <= CRITICAL_TCA_S
        and row["dca"] <= CRITICAL_DCA_M
    ]


def min_row(rows: list[dict[str, float]], key: str) -> dict[str, float] | None:
    finite = [row for row in rows if math.isfinite(row.get(key, math.nan))]
    return min(finite, key=lambda row: row[key]) if finite else None


def control_events(run_dir: Path) -> list[dict[str, object]]:
    events = []
    for row in read_csv(run_dir / "control_events.csv"):
        time = parse_float(row.get("time"))
        if not math.isfinite(time):
            continue
        successful = row.get("successful", "0") in {"1", "true", "True"}
        if not successful:
            continue
        events.append({
            "time": time,
            "vehicle_id": row.get("vehicle_id", ""),
            "type": row.get("type", ""),
        })
    events.sort(key=lambda e: float(e["time"]))
    return events


def exposure_seconds(rows: list[dict[str, float]]) -> float:
    critical = critical_rows(rows)
    if not rows:
        return math.nan
    times = sorted({row["time"] for row in rows if math.isfinite(row["time"])})
    if len(times) < 2:
        return 0.0
    diffs = [b - a for a, b in zip(times, times[1:]) if b > a]
    dt = sorted(diffs)[len(diffs) // 2] if diffs else 0.0
    return len(critical) * dt


def write_dca_svg(replay_rows: list[dict[str, float]], responsive_rows: list[dict[str, float]], output: Path) -> None:
    width, height = 980, 420
    left, right, top, bottom = 72, 24, 36, 64
    plot_w = width - left - right
    plot_h = height - top - bottom
    all_rows = replay_rows + responsive_rows
    times = [row["time"] for row in all_rows if math.isfinite(row["time"])]
    dcas = [row["dca"] for row in all_rows if math.isfinite(row["dca"])]
    if not times or not dcas:
        output.write_text('<svg xmlns="http://www.w3.org/2000/svg" width="980" height="420"><text x="20" y="40">No DCA data available.</text></svg>')
        return
    t0, t1 = min(times), max(times)
    y_max = max(max(dcas), CRITICAL_DCA_M) * 1.12
    y_max = max(12.0, y_max)

    def x_map(t: float) -> float:
        return left + (t - t0) / max(1e-9, t1 - t0) * plot_w

    def y_map(v: float) -> float:
        return top + plot_h - v / max(1e-9, y_max) * plot_h

    def polyline(rows: list[dict[str, float]]) -> str:
        pts = [
            f"{x_map(row['time']):.1f},{y_map(row['dca']):.1f}"
            for row in rows
            if math.isfinite(row["time"]) and math.isfinite(row["dca"])
        ]
        return " ".join(pts)

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{left}" y="23" font-family="Arial" font-size="18" font-weight="700">Distance at closest approach over time</text>',
        f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>',
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>',
    ]
    for frac in [0, 0.25, 0.5, 0.75, 1.0]:
        value = frac * y_max
        y = y_map(value)
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#ececec"/>')
        parts.append(f'<text x="{left - 9}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{value:.0f}</text>')
    tick = math.ceil(t0)
    while tick <= t1 + 1e-9:
        x = x_map(tick)
        parts.append(f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 5}" stroke="#222"/>')
        parts.append(f'<text x="{x:.1f}" y="{top + plot_h + 21}" text-anchor="middle" font-family="Arial" font-size="11">{tick:.0f}</text>')
        tick += 1
    threshold_y = y_map(CRITICAL_DCA_M)
    parts.append(f'<line x1="{left}" y1="{threshold_y:.1f}" x2="{left + plot_w}" y2="{threshold_y:.1f}" stroke="#c62828" stroke-dasharray="5 5"/>')
    parts.append(f'<text x="{left + plot_w - 4}" y="{threshold_y - 7:.1f}" text-anchor="end" font-family="Arial" font-size="11" fill="#c62828">critical DCA threshold ({CRITICAL_DCA_M:g} m)</text>')
    parts.append(f'<polyline points="{polyline(replay_rows)}" fill="none" stroke="#d95f02" stroke-width="2.8"/>')
    parts.append(f'<polyline points="{polyline(responsive_rows)}" fill="none" stroke="#1b9e77" stroke-width="2.8"/>')
    parts.append(f'<rect x="{left + 10}" y="{height - 33}" width="14" height="14" fill="#d95f02"/><text x="{left + 31}" y="{height - 22}" font-family="Arial" font-size="12">Non-responsive replay</text>')
    parts.append(f'<rect x="{left + 190}" y="{height - 33}" width="14" height="14" fill="#1b9e77"/><text x="{left + 211}" y="{height - 22}" font-family="Arial" font-size="12">RECAST responsive</text>')
    parts.append(f'<text x="{left + plot_w / 2}" y="{height - 12}" text-anchor="middle" font-family="Arial" font-size="13">simulation time (s)</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">predicted DCA (m)</text>')
    parts.append("</svg>")
    output.write_text("\n".join(parts))


def build_timeline(replay_rows: list[dict[str, float]], responsive_rows: list[dict[str, float]], responsive_run: Path) -> list[tuple[float, str, str]]:
    timeline = []
    replay_critical = critical_rows(replay_rows)
    responsive_critical = critical_rows(responsive_rows)
    if replay_critical:
        timeline.append((replay_critical[0]["time"], "Replay enters safety violation", f"Non-responsive replay enters TCA <= {CRITICAL_TCA_S:g}s and DCA <= {CRITICAL_DCA_M:g}m."))
    for event in control_events(responsive_run):
        label = str(event["type"]).replace("_", " ")
        timeline.append((float(event["time"]), "RECAST control event", f"Vehicle {event['vehicle_id']} applies {label}."))
    if responsive_critical:
        timeline.append((responsive_critical[0]["time"], "RECAST residual violation", "Responsive run briefly enters the critical conflict region."))
    replay_min = min_row(replay_rows, "dca")
    responsive_min = min_row(responsive_rows, "dca")
    if replay_min:
        timeline.append((replay_min["time"], "Replay closest approach", f"Replay minimum DCA is {replay_min['dca']:.2f} m."))
    if responsive_min:
        timeline.append((responsive_min["time"], "RECAST closest approach", f"Responsive minimum DCA is {responsive_min['dca']:.2f} m."))
    timeline.sort(key=lambda item: item[0])
    return timeline


def video_block(filename: str, title: str, subtitle: str) -> str:
    return f"""
      <section class="video-card">
        <h2>{html.escape(title)}</h2>
        <p>{html.escape(subtitle)}</p>
        <video controls muted preload="metadata" src="recordings/{html.escape(filename)}"></video>
        <div class="video-fallback">Place <code>{html.escape(filename)}</code> in the <code>recordings/</code> folder.</div>
      </section>
    """


def write_html(output_dir: Path, scenario: str, meta: dict[str, str], effects: dict[str, str], timeline: list[tuple[float, str, str]]) -> None:
    replay_exp = parse_float(effects.get("baseline_critical_exposure_s"))
    responsive_exp = parse_float(effects.get("responsive_critical_exposure_s"))
    reduction = parse_float(effects.get("critical_exposure_reduction_s"))
    baseline_dca = parse_float(effects.get("baseline_min_dca_m"))
    responsive_dca = parse_float(effects.get("responsive_min_dca_m"))
    dca_improvement = parse_float(effects.get("min_dca_improvement_m"))

    timeline_html = "\n".join(
        f'<li><span class="time">t={t:.2f}s</span><strong>{html.escape(title)}</strong><p>{html.escape(text)}</p></li>'
        for t, title, text in timeline
    )
    html_text = f"""<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>RECAST Unity Responsive Demo - {html.escape(scenario)}</title>
  <style>
    :root {{ color-scheme: light; --replay: #d95f02; --recast: #1b9e77; --ink: #1f2933; }}
    body {{ margin: 0; font-family: Arial, sans-serif; color: var(--ink); background: #f7f8fa; }}
    header {{ padding: 30px 38px 18px; background: white; border-bottom: 1px solid #dde2e8; }}
    h1 {{ margin: 0 0 8px; font-size: 30px; }}
    h2 {{ margin: 0 0 8px; font-size: 18px; }}
    p {{ line-height: 1.45; }}
    main {{ padding: 24px 38px 44px; }}
    .lede {{ max-width: 980px; margin: 0; color: #46515c; }}
    .grid {{ display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 18px; }}
    .video-card, .card {{ background: white; border: 1px solid #dde2e8; border-radius: 8px; padding: 16px; }}
    video {{ width: 100%; aspect-ratio: 16 / 9; background: #101418; border-radius: 6px; display: block; }}
    video:not([src]), video[src=""] {{ display: none; }}
    .video-fallback {{ margin-top: 8px; color: #697681; font-size: 13px; }}
    .metrics {{ display: grid; grid-template-columns: repeat(6, minmax(0, 1fr)); gap: 10px; margin: 20px 0; }}
    .metric {{ background: white; border: 1px solid #dde2e8; border-radius: 8px; padding: 12px; }}
    .metric span {{ display: block; color: #697681; font-size: 12px; margin-bottom: 5px; }}
    .metric strong {{ font-size: 20px; }}
    .plot {{ margin-top: 18px; background: white; border: 1px solid #dde2e8; border-radius: 8px; padding: 12px; }}
    .plot img {{ max-width: 100%; display: block; }}
    .timeline {{ margin: 18px 0 0; padding: 0; list-style: none; }}
    .timeline li {{ background: white; border: 1px solid #dde2e8; border-radius: 8px; padding: 12px 14px; margin-bottom: 10px; }}
    .timeline p {{ margin: 4px 0 0; color: #4d5964; }}
    .time {{ display: inline-block; min-width: 72px; color: #697681; font-variant-numeric: tabular-nums; }}
    code {{ background: #eef1f4; padding: 1px 4px; border-radius: 4px; }}
    @media (max-width: 900px) {{ .grid, .metrics {{ grid-template-columns: 1fr; }} }}
  </style>
</head>
<body>
  <header>
    <h1>RECAST Responsive Unity Demo: {html.escape(scenario)}</h1>
    <p class="lede">This page is a recording shell for the same mined conflict scenario in two modes: non-responsive replay and RECAST responsive. The Unity videos should be recorded from the same fixed camera so the behavioral contrast is visible without running a live demo.</p>
  </header>
  <main>
    <section class="grid">
      {video_block(f"{scenario}_replay.mp4", "Non-responsive replay", "Vehicles follow the recorded/SUMO plan; safety signals are observed after the fact.")}
      {video_block(f"{scenario}_recast.mp4", "RECAST responsive", "V2V reception updates awareness and changes vehicle behavior in the loop.")}
    </section>

    <section class="metrics">
      <div class="metric"><span>Scenario</span><strong>{html.escape(scenario)}</strong></div>
      <div class="metric"><span>Background vehicles</span><strong>{html.escape(meta.get("background_vehicles", ""))}</strong></div>
      <div class="metric"><span>Replay exposure</span><strong>{replay_exp:.2f}s</strong></div>
      <div class="metric"><span>RECAST exposure</span><strong>{responsive_exp:.2f}s</strong></div>
      <div class="metric"><span>Exposure reduction</span><strong>{reduction:.2f}s</strong></div>
      <div class="metric"><span>Min-DCA effect</span><strong>{dca_improvement:.2f}m</strong></div>
    </section>

    <section class="plot">
      <img src="dca_over_time.svg" alt="DCA over time">
    </section>

    <section>
      <h2>Event Timeline</h2>
      <ol class="timeline">
        {timeline_html}
      </ol>
    </section>

    <section class="card">
      <h2>Recording Inputs</h2>
      <p>Unity replay JSONs are in <code>unity-replays/</code>. Matching copies were also written to <code>DT/Assets/Resources/Replays/</code>, so Unity can load them as Resources.</p>
      <p>Expected recording files: <code>recordings/{scenario}_replay.mp4</code> and <code>recordings/{scenario}_recast.mp4</code>.</p>
      <p>Critical conflict definition: TCA &le; {CRITICAL_TCA_S:g}s and DCA &le; {CRITICAL_DCA_M:g}m. Baseline min DCA: {baseline_dca:.2f} m; RECAST min DCA: {responsive_dca:.2f} m.</p>
    </section>
  </main>
  <script>
    for (const video of document.querySelectorAll('video')) {{
      const fallback = video.nextElementSibling;
      video.addEventListener('loadedmetadata', () => {{
        if (fallback) fallback.style.display = 'none';
      }});
      video.addEventListener('error', () => {{
        if (fallback) fallback.style.display = 'block';
      }});
    }}
  </script>
</body>
</html>
"""
    (output_dir / "index.html").write_text(html_text)


def write_readme(output_dir: Path, scenario: str, replay_resource: str, recast_resource: str) -> None:
    text = f"""# RECAST Unity Responsive Demo

Scenario: `{scenario}`

## Unity Resources

The builder wrote these replay resources into `DT/Assets/Resources/Replays/`:

- `{replay_resource}`
- `{recast_resource}`

## Recording Names

Place your Unity recordings here:

- `recordings/{scenario}_replay.mp4`
- `recordings/{scenario}_recast.mp4`

Then open `index.html`.
"""
    (output_dir / "README.md").write_text(text)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--analysis-dir", type=Path, default=DEFAULT_ANALYSIS_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--scenario", default="C1")
    parser.add_argument("--ego-id", type=int, default=0)
    parser.add_argument("--conflict-id", type=int, default=1)
    parser.add_argument("--conflict-line-distance", type=float, default=35.0)
    parser.add_argument("--coordinate-source", choices=["sumo", "local", "logged"], default="sumo")
    parser.add_argument("--vehicle-lateral-offset-m", type=float, default=3.2)
    parser.add_argument("--resample-interval-ms", type=float, default=16.667)
    parser.add_argument("--max-frames", type=int)
    args = parser.parse_args()

    analysis_dir = args.analysis_dir.resolve()
    output_dir = args.output_dir.resolve()
    scenario = args.scenario.upper()
    meta, effects = load_scenario(analysis_dir, scenario)
    replay_run = resolve_path(meta["replay_run"])
    responsive_run = resolve_path(meta["responsive_run"])

    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "recordings").mkdir(exist_ok=True)
    unity_demo_dir = output_dir / "unity-replays"
    unity_resource_dir = REPO_ROOT / "DT" / "Assets" / "Resources" / "Replays"
    unity_resource_dir.mkdir(parents=True, exist_ok=True)

    exporter = load_export_module()
    replay_name = f"{scenario.lower()}_non_responsive_replay"
    recast_name = f"{scenario.lower()}_recast_responsive"
    replay_payload = export_replay_json(replay_run, unity_demo_dir / f"{replay_name}.json", replay_name, exporter, args)
    recast_payload = export_replay_json(responsive_run, unity_demo_dir / f"{recast_name}.json", recast_name, exporter, args)
    (unity_resource_dir / f"{replay_name}.json").write_text(json.dumps(replay_payload, indent=2))
    (unity_resource_dir / f"{recast_name}.json").write_text(json.dumps(recast_payload, indent=2))

    replay_rows = focal_safety_rows(replay_run)
    responsive_rows = focal_safety_rows(responsive_run)
    write_dca_svg(replay_rows, responsive_rows, output_dir / "dca_over_time.svg")
    timeline = build_timeline(replay_rows, responsive_rows, responsive_run)
    write_html(output_dir, scenario, meta, effects, timeline)
    write_readme(output_dir, scenario, f"{replay_name}.json", f"{recast_name}.json")

    print(f"Wrote demo page: {output_dir / 'index.html'}")
    print(f"Wrote Unity resources: {unity_resource_dir / (replay_name + '.json')}")
    print(f"Wrote Unity resources: {unity_resource_dir / (recast_name + '.json')}")
    print(f"Record videos as: {output_dir / 'recordings' / (scenario + '_replay.mp4')}")
    print(f"Record videos as: {output_dir / 'recordings' / (scenario + '_recast.mp4')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
