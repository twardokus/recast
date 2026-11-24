#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Aggregate large-scale responsiveness safety experiments."""

from __future__ import annotations

import argparse
import csv
import html
import math
from collections import defaultdict
from pathlib import Path


COLORS = ["#d95f02", "#1b9e77", "#7570b3", "#e7298a", "#66a61e"]
SAFETY_VIOLATION_THRESHOLD_M = 30.0
CRITICAL_TTC_THRESHOLD_S = 4.0
CONFLICT_TTC_WINDOW_S = 10.0


def truthy(value: str | None) -> bool:
    return str(value).strip().lower() in {"1", "true", "yes"}


def as_float(value: str | None, default: float = math.nan) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def percentile(values: list[float], q: float) -> float:
    clean = sorted(v for v in values if math.isfinite(v))
    if not clean:
        return math.nan
    idx = min(len(clean) - 1, max(0, round(q * (len(clean) - 1))))
    return clean[idx]


def mean(values: list[float]) -> float:
    clean = [v for v in values if math.isfinite(v)]
    return sum(clean) / len(clean) if clean else math.nan


def stdev(values: list[float]) -> float:
    clean = [v for v in values if math.isfinite(v)]
    if len(clean) < 2:
        return 0.0 if clean else math.nan
    mu = mean(clean)
    return math.sqrt(sum((v - mu) ** 2 for v in clean) / (len(clean) - 1))


def read_metadata(run_dir: Path) -> dict[str, str]:
    path = run_dir / "metadata.csv"
    if not path.exists():
        return {}
    with path.open(newline="") as f:
        return {row.get("parameter", ""): row.get("value", "") for row in csv.DictReader(f)}


def count_responsive_controls(run_dir: Path) -> int:
    path = run_dir / "control_events.csv"
    if not path.exists():
        return 0
    count = 0
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            event_type = row.get("type", "")
            if (
                truthy(row.get("successful"))
                and "slow_down" in event_type
                and not event_type.startswith("scenario_")
            ):
                count += 1
    return count


def summarize_run(group: str, run_dir: Path, sample_stride: int) -> dict:
    metadata = read_metadata(run_dir)
    duration_s = as_float(metadata.get("duration_ms"), 0.0) / 1000.0
    safety_path = run_dir / "safety_events.csv"

    conflict_distances: list[float] = []
    ttc_values: list[float] = []
    closest_conflict_by_time: dict[float, float] = {}
    violation_rows = 0
    hazard_rows = 0
    safety_rows = 0

    if safety_path.exists():
        with safety_path.open(newline="") as f:
            for idx, row in enumerate(csv.DictReader(f)):
                safety_rows += 1
                distance = as_float(row.get("distance_m"))
                time = as_float(row.get("time"))
                ttc = as_float(row.get("ttc_s"))
                is_conflict = (
                    math.isfinite(distance)
                    and math.isfinite(ttc)
                    and 0.0 < ttc <= CONFLICT_TTC_WINDOW_S
                )
                is_violation = (
                    is_conflict
                    and distance < SAFETY_VIOLATION_THRESHOLD_M
                    and ttc <= CRITICAL_TTC_THRESHOLD_S
                )
                if is_conflict:
                    if idx % sample_stride == 0:
                        conflict_distances.append(distance)
                        ttc_values.append(ttc)
                    if math.isfinite(time):
                        closest_conflict_by_time[time] = min(
                            closest_conflict_by_time.get(time, math.inf),
                            distance,
                        )
                if is_violation:
                    violation_rows += 1
                if truthy(row.get("hazard")):
                    hazard_rows += 1

    closest_conflict_distances = [v for v in closest_conflict_by_time.values() if math.isfinite(v)]
    min_distance = min(closest_conflict_distances) if closest_conflict_distances else math.nan
    violation_timesteps = 0
    if safety_path.exists():
        violations_by_time: set[float] = set()
        with safety_path.open(newline="") as f:
            for row in csv.DictReader(f):
                distance = as_float(row.get("distance_m"))
                ttc = as_float(row.get("ttc_s"))
                time = as_float(row.get("time"))
                if (
                    math.isfinite(time)
                    and math.isfinite(distance)
                    and math.isfinite(ttc)
                    and distance < SAFETY_VIOLATION_THRESHOLD_M
                    and 0.0 < ttc <= CRITICAL_TTC_THRESHOLD_S
                ):
                    violations_by_time.add(time)
        violation_timesteps = len(violations_by_time)
    samples_per_second = len(closest_conflict_by_time) / duration_s if duration_s > 0 else math.nan
    violation_seconds = violation_timesteps / samples_per_second if samples_per_second and samples_per_second > 0 else math.nan
    violation_rate_per_min = violation_seconds / duration_s * 60.0 if duration_s > 0 and math.isfinite(violation_seconds) else math.nan

    summary = {
        "group": group,
        "run_dir": str(run_dir),
        "run_name": metadata.get("run_name", run_dir.name),
        "seed": metadata.get("seed", ""),
        "framework_mode": metadata.get("framework_mode", ""),
        "duration_s": duration_s,
        "safety_rows": safety_rows,
        "hazard_rows": hazard_rows,
        "safety_violation_rows": violation_rows,
        "safety_violation_timesteps": violation_timesteps,
        "safety_violation_seconds": violation_seconds,
        "safety_violation_rate_per_min": violation_rate_per_min,
        "responsive_interventions": count_responsive_controls(run_dir),
        "min_distance_m": min_distance,
        "closest_distance_p05_m": percentile(closest_conflict_distances, 0.05),
        "closest_distance_p50_m": percentile(closest_conflict_distances, 0.50),
        "ttc_p05_s": percentile(ttc_values, 0.05),
        "ttc_p50_s": percentile(ttc_values, 0.50),
        "ttc_p95_s": percentile(ttc_values, 0.95),
        "v2v_delivery_successes": as_float(metadata.get("v2v_delivery_successes"), 0.0),
        "v2v_delivery_drops": as_float(metadata.get("v2v_delivery_drops"), 0.0),
    }
    summary["_distances"] = conflict_distances
    summary["_ttc_values"] = ttc_values
    summary["_closest_distances"] = closest_conflict_distances
    return summary


def parse_groups(specs: list[str]) -> list[tuple[str, list[Path]]]:
    groups = []
    for spec in specs:
        if "=" not in spec:
            raise SystemExit(f"group spec must be Label=dir[,dir...]: {spec}")
        label, raw_paths = spec.split("=", 1)
        paths = [Path(part) for part in raw_paths.split(",") if part.strip()]
        missing = [str(path) for path in paths if not path.exists()]
        if missing:
            raise SystemExit(f"missing run dirs for {label}: {', '.join(missing)}")
        groups.append((label, paths))
    return groups


def svg_axes(width: int, height: int, left: int, top: int, plot_w: int, plot_h: int) -> list[str]:
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>',
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>',
    ]


def write_cdf_plot(group_values: dict[str, list[float]],
                   output_path: Path,
                   title: str,
                   x_label: str,
                   max_x: float,
                   tick_step: float) -> None:
    width, height = 860, 480
    left, top, right, bottom = 76, 34, 30, 70
    plot_w = width - left - right
    plot_h = height - top - bottom
    parts = svg_axes(width, height, left, top, plot_w, plot_h)
    parts.append(f'<text x="{left}" y="23" font-family="Arial" font-size="18" font-weight="700">{html.escape(title)}</text>')

    tick = 0.0
    while tick <= max_x + 1e-9:
        x = left + tick / max_x * plot_w
        parts.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + plot_h}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 5}" stroke="#222"/>')
        parts.append(f'<text x="{x:.1f}" y="{top + plot_h + 22}" text-anchor="middle" font-family="Arial" font-size="11">{tick:g}</text>')
        tick += tick_step
    for frac in [0, 0.25, 0.5, 0.75, 1.0]:
        y = top + plot_h - frac * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{frac:.2g}</text>')

    for idx, (label, values) in enumerate(group_values.items()):
        clean = sorted(v for v in values if math.isfinite(v) and 0.0 <= v <= max_x)
        if not clean:
            continue
        n = len(clean)
        points = []
        for k, value in enumerate(clean):
            x = left + value / max_x * plot_w
            y = top + plot_h - (k + 1) / n * plot_h
            points.append(f"{x:.1f},{y:.1f}")
        color = COLORS[idx % len(COLORS)]
        parts.append(f'<polyline points="{" ".join(points)}" fill="none" stroke="{color}" stroke-width="2.5"/>')
        lx = left + 18
        ly = top + 25 + idx * 22
        parts.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 24}" y2="{ly}" stroke="{color}" stroke-width="3"/>')
        parts.append(f'<text x="{lx + 32}" y="{ly + 4}" font-family="Arial" font-size="12">{html.escape(label)}</text>')

    parts.append(f'<text x="{left + plot_w / 2}" y="{height - 18}" text-anchor="middle" font-family="Arial" font-size="13">{html.escape(x_label)}</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">CDF</text>')
    parts.append("</svg>")
    output_path.write_text("\n".join(parts))


def write_seed_dot_plot(summaries: list[dict], output_path: Path, metric: str, title: str, y_label: str) -> None:
    width, height = 860, 480
    left, top, right, bottom = 76, 34, 30, 88
    plot_w = width - left - right
    plot_h = height - top - bottom
    groups = list(dict.fromkeys(row["group"] for row in summaries))
    values = [float(row[metric]) for row in summaries if math.isfinite(float(row[metric]))]
    max_y = max(values + [1.0])
    if metric == "min_distance_m":
        max_y = max(40.0, max_y * 1.15)
    else:
        max_y *= 1.2
    parts = svg_axes(width, height, left, top, plot_w, plot_h)
    parts.append(f'<text x="{left}" y="23" font-family="Arial" font-size="18" font-weight="700">{html.escape(title)}</text>')

    y_step = 10.0 if max_y <= 80 else 25.0
    tick = 0.0
    while tick <= max_y + 1e-9:
        y = top + plot_h - tick / max_y * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{tick:g}</text>')
        tick += y_step

    group_w = plot_w / max(1, len(groups))
    for idx, group in enumerate(groups):
        cx = left + group_w * (idx + 0.5)
        color = COLORS[idx % len(COLORS)]
        rows = [row for row in summaries if row["group"] == group]
        vals = [float(row[metric]) for row in rows if math.isfinite(float(row[metric]))]
        mu = mean(vals)
        if math.isfinite(mu):
            y = top + plot_h - mu / max_y * plot_h
            parts.append(f'<line x1="{cx - group_w * 0.25:.1f}" y1="{y:.1f}" x2="{cx + group_w * 0.25:.1f}" y2="{y:.1f}" stroke="{color}" stroke-width="3"/>')
        for j, row in enumerate(rows):
            value = float(row[metric])
            if not math.isfinite(value):
                continue
            jitter = (j - (len(rows) - 1) / 2.0) * min(18.0, group_w * 0.12)
            x = cx + jitter
            y = top + plot_h - value / max_y * plot_h
            parts.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4.5" fill="{color}" opacity="0.78"/>')
        parts.append(f'<text x="{cx:.1f}" y="{top + plot_h + 24}" text-anchor="middle" font-family="Arial" font-size="11">{html.escape(group)}</text>')

    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">{html.escape(y_label)}</text>')
    parts.append("</svg>")
    output_path.write_text("\n".join(parts))


def write_html_report(output_dir: Path, title: str, description: str, group_rows: list[dict]) -> None:
    keys = [
        "runs",
        "min_distance_m_mean",
        "safety_violation_rate_per_min_mean",
        "responsive_interventions_mean",
        "ttc_p05_s_mean",
        "v2v_delivery_successes_mean",
        "v2v_delivery_drops_mean",
    ]
    header = "".join(f"<th>{html.escape(key)}</th>" for key in ["group"] + keys)
    rows = []
    for row in group_rows:
        cells = "".join(f"<td>{html.escape(str(row.get(key, '')))}</td>" for key in keys)
        rows.append(f"<tr><th>{html.escape(row['group'])}</th>{cells}</tr>")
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
  <h2>Distribution Plots</h2>
  <img src="closest_distance_cdf.svg" alt="closest distance CDF">
  <img src="ttc_cdf.svg" alt="TTC CDF">
  <h2>Per-Seed Outcomes</h2>
  <img src="min_distance_by_seed.svg" alt="minimum distance by seed">
  <img src="safety_violation_rate_by_seed.svg" alt="safety violation rate by seed">
</body>
</html>
"""
    (output_dir / "large_scale_safety_report.html").write_text(body)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--groups", nargs="+", required=True, help="Specs like Label=dir1,dir2")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--title", default="Large-Scale Safety Evaluation")
    parser.add_argument("--description", default="Aggregated safety outcomes across longer SUMO runs.")
    parser.add_argument("--sample-stride", type=int, default=5, help="Downsample pairwise rows for pooled CDFs.")
    args = parser.parse_args()

    groups = parse_groups(args.groups)
    args.output_dir.mkdir(parents=True, exist_ok=True)

    summaries = []
    for label, paths in groups:
        for path in paths:
            summaries.append(summarize_run(label, path, max(1, args.sample_stride)))

    public_summaries = [{k: v for k, v in row.items() if not k.startswith("_")} for row in summaries]
    run_summary_path = args.output_dir / "large_scale_run_summary.csv"
    with run_summary_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(public_summaries[0].keys()))
        writer.writeheader()
        writer.writerows(public_summaries)

    group_rows = []
    numeric_keys = [
        "min_distance_m",
        "closest_distance_p05_m",
        "closest_distance_p50_m",
        "safety_violation_rate_per_min",
        "responsive_interventions",
        "ttc_p05_s",
        "ttc_p50_s",
        "ttc_p95_s",
        "v2v_delivery_successes",
        "v2v_delivery_drops",
    ]
    for label, _ in groups:
        rows = [row for row in summaries if row["group"] == label]
        group_row = {"group": label, "runs": len(rows)}
        for key in numeric_keys:
            values = [float(row[key]) for row in rows]
            group_row[f"{key}_mean"] = round(mean(values), 4)
            group_row[f"{key}_std"] = round(stdev(values), 4)
        group_rows.append(group_row)

    group_summary_path = args.output_dir / "large_scale_group_summary.csv"
    with group_summary_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(group_rows[0].keys()))
        writer.writeheader()
        writer.writerows(group_rows)

    distances_by_group: dict[str, list[float]] = defaultdict(list)
    ttc_by_group: dict[str, list[float]] = defaultdict(list)
    for row in summaries:
        distances_by_group[row["group"]].extend(row["_closest_distances"][:: max(1, args.sample_stride)])
        ttc_by_group[row["group"]].extend(row["_ttc_values"])

    max_distance = max([percentile(values, 0.98) for values in distances_by_group.values() if values] + [60.0])
    max_distance = max(60.0, min(150.0, max_distance))
    write_cdf_plot(distances_by_group, args.output_dir / "closest_distance_cdf.svg",
                   f"{args.title}: closing-conflict distance distribution",
                   f"closest distance for TTC <= {CONFLICT_TTC_WINDOW_S:g}s (m)",
                   max_distance,
                   10.0 if max_distance <= 80.0 else 25.0)
    write_cdf_plot(ttc_by_group, args.output_dir / "ttc_cdf.svg",
                   f"{args.title}: TTC distribution",
                   "time to collision (s)", 12.0, 2.0)
    write_seed_dot_plot(summaries, args.output_dir / "min_distance_by_seed.svg",
                        "min_distance_m", f"{args.title}: minimum distance by seed",
                        "minimum distance (m)")
    write_seed_dot_plot(summaries, args.output_dir / "safety_violation_rate_by_seed.svg",
                        "safety_violation_rate_per_min", f"{args.title}: safety violation rate by seed",
                        f"seconds with distance < {SAFETY_VIOLATION_THRESHOLD_M:g}m and TTC <= {CRITICAL_TTC_THRESHOLD_S:g}s per minute")
    write_html_report(args.output_dir, args.title, args.description, group_rows)

    print(f"Wrote: {run_summary_path}")
    print(f"Wrote: {group_summary_path}")
    print(f"Wrote: {args.output_dir / 'large_scale_safety_report.html'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
