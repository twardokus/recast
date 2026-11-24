#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Summarize safety outcomes for replay vs responsive RECAST runs."""

from __future__ import annotations

import argparse
import csv
import html
import math
from collections import defaultdict
from pathlib import Path


COLORS = ["#d95f02", "#1b9e77", "#7570b3", "#e7298a", "#66a61e"]


def read_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def as_float(row: dict[str, str], key: str, default: float = math.nan) -> float:
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return default


def truthy(value: str | None) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes"}


def percentile(values: list[float], q: float) -> float:
    clean = sorted(v for v in values if math.isfinite(v))
    if not clean:
        return math.nan
    idx = min(len(clean) - 1, max(0, round(q * (len(clean) - 1))))
    return clean[idx]


def load_run(label: str, path: Path, vehicle_ids: set[int] | None = None) -> dict:
    safety = read_csv(path / "safety_events.csv")
    controls = read_csv(path / "control_events.csv")
    trajectories = read_csv(path / "trajectories.csv")
    if vehicle_ids is not None:
        safety = [
            row for row in safety
            if int(float(row.get("ego_id", -1) or -1)) in vehicle_ids
            and int(float(row.get("other_id", -1) or -1)) in vehicle_ids
        ]
        controls = [
            row for row in controls
            if int(float(row.get("vehicle_id", -1) or -1)) in vehicle_ids
        ]
        trajectories = [
            row for row in trajectories
            if int(float(row.get("vehicle_id", -1) or -1)) in vehicle_ids
        ]
    metadata = read_csv(path / "metadata.csv")
    meta = {row.get("parameter", ""): row.get("value", "") for row in metadata}
    return {
        "label": label,
        "path": path,
        "safety": safety,
        "controls": controls,
        "trajectories": trajectories,
        "metadata": meta,
    }


def hazard_episodes(safety: list[dict[str, str]], max_gap_s: float = 0.25) -> list[dict]:
    rows = sorted(
        (row for row in safety if truthy(row.get("hazard"))),
        key=lambda r: (
            int(float(r.get("ego_id", 0) or 0)),
            int(float(r.get("other_id", 0) or 0)),
            r.get("relation", ""),
            as_float(r, "time", 0.0),
        ),
    )
    episodes: list[dict] = []
    current: dict | None = None
    for row in rows:
        key = (row.get("ego_id"), row.get("other_id"), row.get("relation"))
        time = as_float(row, "time", 0.0)
        distance = as_float(row, "distance_m")
        ttc = as_float(row, "ttc_s")
        if current is None or current["key"] != key or time - current["end"] > max_gap_s:
            current = {
                "key": key,
                "ego_id": int(float(row.get("ego_id", 0) or 0)),
                "other_id": int(float(row.get("other_id", 0) or 0)),
                "relation": row.get("relation", ""),
                "start": time,
                "end": time,
                "min_distance_m": distance,
                "min_ttc_s": ttc if ttc > 0 else math.nan,
                "communication_available": truthy(row.get("communication_available")),
            }
            episodes.append(current)
            continue
        current["end"] = time
        if math.isfinite(distance):
            current["min_distance_m"] = min(current["min_distance_m"], distance)
        if ttc > 0:
            if not math.isfinite(current["min_ttc_s"]):
                current["min_ttc_s"] = ttc
            else:
                current["min_ttc_s"] = min(current["min_ttc_s"], ttc)
        current["communication_available"] = (
            current["communication_available"] or truthy(row.get("communication_available"))
        )
    return episodes


def alert_metrics(episodes: list[dict], controls: list[dict[str, str]]) -> tuple[int, int, int]:
    alert_controls = [
        {
            "time": as_float(row, "time", 0.0),
            "vehicle_id": int(float(row.get("vehicle_id", 0) or 0)),
            "type": row.get("type", ""),
        }
        for row in controls
        if truthy(row.get("successful"))
        and "slow_down" in row.get("type", "")
        and not row.get("type", "").startswith("scenario_")
    ]

    true_alerts = 0
    missed_alerts = 0
    matched_controls: set[int] = set()
    for ep in episodes:
        match_idx = None
        for idx, control in enumerate(alert_controls):
            if control["vehicle_id"] != ep["ego_id"]:
                continue
            if ep["start"] - 0.25 <= control["time"] <= ep["end"] + 0.75:
                match_idx = idx
                break
        if match_idx is None:
            missed_alerts += 1
        else:
            true_alerts += 1
            matched_controls.add(match_idx)

    false_alerts = len(alert_controls) - len(matched_controls)
    return true_alerts, missed_alerts, false_alerts


def lane_change_count(trajectories: list[dict[str, str]]) -> int:
    by_vehicle: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in trajectories:
        by_vehicle[row.get("vehicle_id", "")].append(row)

    count = 0
    for rows in by_vehicle.values():
        rows.sort(key=lambda row: as_float(row, "time", 0.0))
        previous = None
        for row in rows:
            lane = row.get("lane_id") or row.get("lane_index")
            if previous is not None and lane and previous and lane != previous:
                count += 1
            if lane:
                previous = lane
    return count


def min_distance_trace(safety: list[dict[str, str]]) -> list[tuple[float, float]]:
    by_time: dict[float, float] = {}
    for row in safety:
        time = as_float(row, "time")
        distance = as_float(row, "distance_m")
        if not math.isfinite(time) or not math.isfinite(distance):
            continue
        by_time[time] = min(by_time.get(time, math.inf), distance)
    return sorted((t, d) for t, d in by_time.items() if math.isfinite(d))


def summarize(run: dict) -> dict:
    safety = run["safety"]
    controls = run["controls"]
    trajectories = run["trajectories"]
    episodes = hazard_episodes(safety)
    true_alerts, missed_alerts, false_alerts = alert_metrics(episodes, controls)
    ttc_values = [as_float(row, "ttc_s") for row in safety]
    ttc_values = [v for v in ttc_values if math.isfinite(v) and v > 0 and v <= 30.0]
    distances = [as_float(row, "distance_m") for row in safety]
    distances = [v for v in distances if math.isfinite(v)]
    emergency_brakes = sum(
        1
        for row in controls
        if truthy(row.get("successful"))
        and "slow_down" in row.get("type", "")
        and not row.get("type", "").startswith("scenario_")
        and (as_float(row, "decel", 0.0) >= 6.0 or as_float(row, "target_speed", 1.0) <= 0.1)
    )
    jammed_hazards = sum(1 for ep in episodes if not ep["communication_available"])
    summary = {
        "label": run["label"],
        "path": str(run["path"]),
        "framework_mode": run["metadata"].get("framework_mode", ""),
        "duration_ms": run["metadata"].get("duration_ms", ""),
        "safety_rows": len(safety),
        "hazard_episodes": len(episodes),
        "jammed_hazard_episodes": jammed_hazards,
        "true_alerts": true_alerts,
        "missed_alerts": missed_alerts,
        "false_alerts": false_alerts,
        "emergency_brakes": emergency_brakes,
        "lane_changes": lane_change_count(trajectories),
        "min_distance_m": min(distances) if distances else math.nan,
        "ttc_p05_s": percentile(ttc_values, 0.05),
        "ttc_p50_s": percentile(ttc_values, 0.50),
        "ttc_p95_s": percentile(ttc_values, 0.95),
        "v2v_delivery_successes": run["metadata"].get("v2v_delivery_successes", ""),
        "v2v_delivery_drops": run["metadata"].get("v2v_delivery_drops", ""),
    }
    run["episodes"] = episodes
    run["summary"] = summary
    run["ttc_values"] = ttc_values
    run["distance_trace"] = min_distance_trace(safety)
    return summary


def svg_polyline(points: list[tuple[float, float]], color: str, width: float = 2.0) -> str:
    if not points:
        return ""
    data = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    return f'<polyline points="{data}" fill="none" stroke="{color}" stroke-width="{width}" />'


def write_ttc_cdf(runs: list[dict], path: Path, title: str = "TTC distribution by execution mode") -> None:
    width, height = 820, 480
    left, top, right, bottom = 72, 32, 28, 68
    plot_w = width - left - right
    plot_h = height - top - bottom
    max_x = 12.0
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{left}" y="22" font-family="Arial" font-size="18" font-weight="700">{html.escape(title)}</text>',
        f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>',
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>',
    ]
    for tick in range(0, 13, 2):
        x = left + tick / max_x * plot_w
        parts.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + plot_h}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 5}" stroke="#222"/>')
        parts.append(f'<text x="{x:.1f}" y="{top + plot_h + 22}" text-anchor="middle" font-family="Arial" font-size="11">{tick}</text>')
    for tick in [0, 0.25, 0.5, 0.75, 1.0]:
        y = top + plot_h - tick * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{tick:.2g}</text>')
    parts.append(f'<text x="{left + plot_w / 2}" y="{height - 18}" text-anchor="middle" font-family="Arial" font-size="13">time to collision (s)</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">CDF</text>')

    for idx, run in enumerate(runs):
        values = sorted(v for v in run["ttc_values"] if v <= max_x)
        if not values:
            continue
        points = []
        n = len(values)
        for k, value in enumerate(values):
            x = left + min(max_x, value) / max_x * plot_w
            y = top + plot_h - (k + 1) / n * plot_h
            points.append((x, y))
        color = COLORS[idx % len(COLORS)]
        parts.append(svg_polyline(points, color, 2.5))
        lx = left + 18
        ly = top + 25 + idx * 22
        parts.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 24}" y2="{ly}" stroke="{color}" stroke-width="3"/>')
        parts.append(f'<text x="{lx + 32}" y="{ly + 4}" font-family="Arial" font-size="12">{html.escape(run["label"])}</text>')
    parts.append("</svg>")
    path.write_text("\n".join(parts))


def write_min_distance_plot(runs: list[dict], path: Path, title: str = "Closest vehicle-pair distance over time") -> None:
    width, height = 860, 480
    left, top, right, bottom = 72, 32, 28, 68
    plot_w = width - left - right
    plot_h = height - top - bottom
    times = [t for run in runs for t, _ in run["distance_trace"]]
    distances = [d for run in runs for _, d in run["distance_trace"]]
    if not times or not distances:
        path.write_text("<svg xmlns='http://www.w3.org/2000/svg'></svg>")
        return
    min_t, max_t = min(times), max(times)
    max_d = max(40.0, min(150.0, percentile(distances, 0.98)))
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{left}" y="22" font-family="Arial" font-size="18" font-weight="700">{html.escape(title)}</text>',
        f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>',
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>',
    ]
    first_time_tick = math.ceil(min_t)
    last_time_tick = math.floor(max_t)
    time_ticks = list(range(first_time_tick, last_time_tick + 1))
    if len(time_ticks) > 12:
        step = math.ceil(len(time_ticks) / 10)
        time_ticks = time_ticks[::step]
    for tick in time_ticks:
        x = left + (tick - min_t) / max(1e-9, max_t - min_t) * plot_w
        parts.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + plot_h}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 5}" stroke="#222"/>')
        parts.append(f'<text x="{x:.1f}" y="{top + plot_h + 22}" text-anchor="middle" font-family="Arial" font-size="11">{tick}</text>')
    distance_tick_step = 10.0 if max_d <= 80.0 else 25.0
    distance_ticks = [0.0]
    tick = distance_tick_step
    while tick <= max_d + 1e-9:
        distance_ticks.append(tick)
        tick += distance_tick_step
    for tick in distance_ticks:
        y = top + plot_h - tick / max_d * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{tick:g}</text>')
    for threshold, color, label in [(30, "#999", "safety violation threshold")]:
        if threshold <= max_d:
            y = top + plot_h - threshold / max_d * plot_h
            parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="{color}" stroke-dasharray="5 4"/>')
            parts.append(f'<text x="{left + plot_w - 4}" y="{y - 4:.1f}" text-anchor="end" font-family="Arial" font-size="11" fill="{color}">{label}</text>')
    for idx, run in enumerate(runs):
        points = []
        for time, distance in run["distance_trace"]:
            x = left + (time - min_t) / max(1e-9, max_t - min_t) * plot_w
            y = top + plot_h - min(distance, max_d) / max_d * plot_h
            points.append((x, y))
        color = COLORS[idx % len(COLORS)]
        parts.append(svg_polyline(points, color, 2.0))
        lx = left + 18
        ly = top + 25 + idx * 22
        parts.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 24}" y2="{ly}" stroke="{color}" stroke-width="3"/>')
        parts.append(f'<text x="{lx + 32}" y="{ly + 4}" font-family="Arial" font-size="12">{html.escape(run["label"])}</text>')
    parts.append(f'<text x="{left + plot_w / 2}" y="{height - 18}" text-anchor="middle" font-family="Arial" font-size="13">simulation time (s)</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">nearest pair distance (m)</text>')
    parts.append("</svg>")
    path.write_text("\n".join(parts))


def write_html_report(runs: list[dict],
                      summaries: list[dict],
                      output_dir: Path,
                      title: str,
                      description: str) -> None:
    rows = []
    keys = [
        "framework_mode",
        "hazard_episodes",
        "true_alerts",
        "missed_alerts",
        "false_alerts",
        "emergency_brakes",
        "lane_changes",
        "min_distance_m",
        "ttc_p05_s",
        "v2v_delivery_successes",
        "v2v_delivery_drops",
    ]
    for summary in summaries:
        cells = "".join(f"<td>{html.escape(str(summary.get(key, '')))}</td>" for key in keys)
        rows.append(f"<tr><th>{html.escape(summary['label'])}</th>{cells}</tr>")
    header = "".join(f"<th>{html.escape(key)}</th>" for key in ["run"] + keys)
    body = f"""<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>{html.escape(title)}</title>
  <style>
    body {{ font-family: Arial, sans-serif; margin: 28px; color: #222; }}
    table {{ border-collapse: collapse; margin: 18px 0 28px; font-size: 13px; }}
    th, td {{ border: 1px solid #ddd; padding: 7px 9px; text-align: right; }}
    th:first-child, td:first-child {{ text-align: left; }}
    img {{ max-width: 100%; border: 1px solid #ddd; margin: 10px 0 24px; }}
    .note {{ max-width: 920px; line-height: 1.45; }}
  </style>
</head>
<body>
  <h1>{html.escape(title)}</h1>
  <p class="note">{html.escape(description)}</p>
  <table><thead><tr>{header}</tr></thead><tbody>{''.join(rows)}</tbody></table>
  <h2>Figures</h2>
  <img src="ttc_cdf.svg" alt="TTC CDF">
  <img src="min_distance_over_time.svg" alt="minimum distance over time">
</body>
</html>
"""
    (output_dir / "responsive_safety_report.html").write_text(body)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", nargs="+", required=True, help="Run specs in the form Label=/path/to/run")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--vehicle-ids", default="", help="Optional comma-separated vehicle ids to include.")
    parser.add_argument("--title", default="Responsive Safety Comparison")
    parser.add_argument(
        "--description",
        default=(
            "Non-responsive replay keeps the source trajectory fixed and reconstructs "
            "alert availability afterward. RECAST responsive runs the same source with "
            "V2V reception/loss affecting vehicle behavior in the loop."
        ),
    )
    args = parser.parse_args()

    vehicle_ids = None
    if args.vehicle_ids.strip():
        vehicle_ids = {int(part) for part in args.vehicle_ids.split(",") if part.strip()}

    runs = []
    for spec in args.runs:
        if "=" not in spec:
            raise SystemExit(f"run spec must be Label=/path/to/run: {spec}")
        label, raw_path = spec.split("=", 1)
        path = Path(raw_path)
        if not path.exists():
            raise SystemExit(f"run path does not exist: {path}")
        runs.append(load_run(label, path, vehicle_ids))

    args.output_dir.mkdir(parents=True, exist_ok=True)
    summaries = [summarize(run) for run in runs]

    summary_path = args.output_dir / "responsive_safety_summary.csv"
    with summary_path.open("w", newline="") as f:
        fieldnames = list(summaries[0].keys())
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(summaries)

    write_ttc_cdf(runs, args.output_dir / "ttc_cdf.svg", f"{args.title}: TTC distribution")
    write_min_distance_plot(runs, args.output_dir / "min_distance_over_time.svg", f"{args.title}: closest distance")
    write_html_report(runs, summaries, args.output_dir, args.title, args.description)

    print(f"Wrote: {summary_path}")
    print(f"Wrote: {args.output_dir / 'ttc_cdf.svg'}")
    print(f"Wrote: {args.output_dir / 'min_distance_over_time.svg'}")
    print(f"Wrote: {args.output_dir / 'responsive_safety_report.html'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
