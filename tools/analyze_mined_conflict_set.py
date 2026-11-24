#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Plot aggregate outcomes across mined intersection-conflict scenarios."""

from __future__ import annotations

import argparse
import csv
import html
import json
import math
import random
from pathlib import Path


CRITICAL_TCA_S = 4.0
CRITICAL_DCA_M = 8.0
NEAR_DCA_M = 15.0

COLORS = {
    "replay": "#d95f02",
    "responsive": "#1b9e77",
    "jammed": "#7570b3",
}


def metric(candidate: dict, mode: str, key: str) -> float:
    try:
        return float(candidate["metrics"][mode][key])
    except (KeyError, TypeError, ValueError):
        return math.nan


def background_count(candidate: dict) -> int:
    try:
        return int(candidate["metrics"]["background_vehicles"])
    except (KeyError, TypeError, ValueError):
        return 0


def control_present(candidate: dict, mode: str, control: str) -> bool:
    return control in set(candidate.get("controls", {}).get(mode, []))


def run_conflict_metrics(run_dir: Path) -> dict:
    path = run_dir / "safety_events.csv"
    metrics = {
        "min_dca_m": math.nan,
        "min_tca_s": math.nan,
        "critical_conflict_rows": 0,
        "critical_conflict_seconds": math.nan,
        "near_conflict_rows": 0,
        "near_conflict_seconds": math.nan,
    }
    if not path.exists():
        return metrics

    min_dca = math.inf
    min_tca = math.inf
    critical = 0
    near = 0
    observed_times: list[float] = []
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            ids = {row.get("ego_id"), row.get("other_id")}
            if ids != {"0", "1"}:
                continue
            try:
                time = float(row.get("time", "nan"))
                tca = float(row.get("tca_s", "nan"))
                dca = float(row.get("dca_m", "nan"))
            except ValueError:
                continue
            if math.isfinite(time):
                observed_times.append(time)
            if not (math.isfinite(tca) and math.isfinite(dca) and tca > 0.0):
                continue
            min_dca = min(min_dca, dca)
            min_tca = min(min_tca, tca)
            if tca <= CRITICAL_TCA_S and dca <= NEAR_DCA_M:
                near += 1
            if tca <= CRITICAL_TCA_S and dca <= CRITICAL_DCA_M:
                critical += 1

    metrics["min_dca_m"] = min_dca if math.isfinite(min_dca) else math.nan
    metrics["min_tca_s"] = min_tca if math.isfinite(min_tca) else math.nan
    metrics["critical_conflict_rows"] = critical
    metrics["near_conflict_rows"] = near
    unique_times = sorted(set(observed_times))
    dt = 0.0
    if len(unique_times) > 1:
        diffs = [b - a for a, b in zip(unique_times, unique_times[1:]) if b > a]
        if diffs:
            dt = sorted(diffs)[len(diffs) // 2]
    metrics["critical_conflict_seconds"] = critical * dt if dt > 0 else math.nan
    metrics["near_conflict_seconds"] = near * dt if dt > 0 else math.nan
    return metrics


def enrich_candidate(candidate: dict) -> dict:
    enriched = dict(candidate)
    kinematic = {}
    for mode in ("replay", "responsive", "jammed"):
        run = candidate.get("runs", {}).get(mode, "")
        kinematic[mode] = run_conflict_metrics(Path(run)) if run else {
            "min_dca_m": math.nan,
            "min_tca_s": math.nan,
            "critical_conflict_rows": 0,
            "near_conflict_rows": 0,
        }
    enriched["kinematic"] = kinematic
    return enriched


def kin(candidate: dict, mode: str, key: str) -> float:
    try:
        return float(candidate["kinematic"][mode][key])
    except (KeyError, TypeError, ValueError):
        return math.nan


def svg_header(width: int, height: int) -> list[str]:
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
    ]


def mean(values: list[float]) -> float:
    clean = [v for v in values if math.isfinite(v)]
    return sum(clean) / len(clean) if clean else math.nan


def bootstrap_ci(values: list[float], iterations: int = 4000) -> tuple[float, float, float]:
    clean = [v for v in values if math.isfinite(v)]
    if not clean:
        return math.nan, math.nan, math.nan
    if len(clean) == 1:
        return clean[0], clean[0], clean[0]
    rng = random.Random(12345)
    means = []
    for _ in range(iterations):
        sample = [clean[rng.randrange(len(clean))] for _ in clean]
        means.append(sum(sample) / len(sample))
    means.sort()
    lo = means[int(0.025 * (len(means) - 1))]
    hi = means[int(0.975 * (len(means) - 1))]
    return sum(clean) / len(clean), lo, hi


def scenario_effects(candidates: list[dict], include_jammed: bool) -> tuple[list[float], list[float]]:
    exposure_reductions = []
    dca_improvements = []
    for c in candidates:
        unsafe_exposure = unsafe_critical_seconds(c, include_jammed)
        responsive_exposure = kin(c, "responsive", "critical_conflict_seconds")
        if math.isfinite(unsafe_exposure) and math.isfinite(responsive_exposure):
            exposure_reductions.append(unsafe_exposure - responsive_exposure)

        unsafe_distance = unsafe_dca(c, include_jammed)
        responsive_distance = kin(c, "responsive", "min_dca_m")
        if math.isfinite(unsafe_distance) and math.isfinite(responsive_distance):
            dca_improvements.append(responsive_distance - unsafe_distance)
    return exposure_reductions, dca_improvements


def selected_modes(include_jammed: bool) -> list[tuple[str, str]]:
    modes = [("replay", "Replay"), ("responsive", "RECAST")]
    if include_jammed:
        modes.append(("jammed", "Jammed"))
    return modes


def write_min_dca_by_scenario(candidates: list[dict], output: Path, include_jammed: bool) -> None:
    width, height = 980, 520
    left, top, right, bottom = 72, 42, 28, 86
    plot_w = width - left - right
    plot_h = height - top - bottom
    modes = selected_modes(include_jammed)
    max_y = max(
        [kin(c, mode, "min_dca_m") for c in candidates for mode, _ in modes if math.isfinite(kin(c, mode, "min_dca_m"))]
        + [20.0]
    )
    max_y = max(20.0, max_y * 1.15)
    parts = svg_header(width, height)
    parts.append(f'<text x="{left}" y="26" font-family="Arial" font-size="18" font-weight="700">Mined conflict scenarios: minimum DCA</text>')
    parts.append(f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>')
    parts.append(f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>')
    tick = 0
    while tick <= max_y + 1e-9:
        y = top + plot_h - tick / max_y * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{tick}</text>')
        tick += 5
    for threshold, label, color in [
        (CRITICAL_DCA_M, "critical DCA threshold", "#c62828"),
        (NEAR_DCA_M, "near-conflict DCA threshold", "#999"),
    ]:
        if threshold <= max_y:
            y = top + plot_h - threshold / max_y * plot_h
            parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="{color}" stroke-dasharray="5 4"/>')
            parts.append(f'<text x="{left + plot_w - 4}" y="{y - 4:.1f}" text-anchor="end" font-family="Arial" font-size="11" fill="{color}">{label}</text>')

    group_w = plot_w / max(1, len(candidates))
    bar_w = group_w / 4.2
    for idx, candidate in enumerate(candidates):
        gx = left + idx * group_w + group_w / 2
        for j, (mode, _) in enumerate(modes):
            value = kin(candidate, mode, "min_dca_m")
            if not math.isfinite(value):
                continue
            x = gx + (j - 1) * bar_w
            h = value / max_y * plot_h
            y = top + plot_h - h
            parts.append(f'<rect x="{x - bar_w * 0.38:.1f}" y="{y:.1f}" width="{bar_w * 0.76:.1f}" height="{h:.1f}" fill="{COLORS[mode]}"/>')
        label = f"C{candidate.get('rank', idx + 1)}"
        parts.append(f'<text x="{gx:.1f}" y="{top + plot_h + 24}" text-anchor="middle" font-family="Arial" font-size="11">{html.escape(label)}</text>')
        parts.append(f'<text x="{gx:.1f}" y="{top + plot_h + 40}" text-anchor="middle" font-family="Arial" font-size="10" fill="#555">bg={background_count(candidate)}</text>')

    for j, (_, label) in enumerate(modes):
        lx = left + 20 + j * 150
        ly = height - 22
        mode = modes[j][0]
        parts.append(f'<rect x="{lx}" y="{ly - 11}" width="14" height="14" fill="{COLORS[mode]}"/>')
        parts.append(f'<text x="{lx + 20}" y="{ly + 1}" font-family="Arial" font-size="12">{label}</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">minimum predicted DCA (m)</text>')
    parts.append("</svg>")
    output.write_text("\n".join(parts))


def unsafe_dca(candidate: dict, include_jammed: bool) -> float:
    replay = kin(candidate, "replay", "min_dca_m")
    if not include_jammed:
        return replay
    return min(replay, kin(candidate, "jammed", "min_dca_m"))


def unsafe_critical_seconds(candidate: dict, include_jammed: bool) -> float:
    replay = kin(candidate, "replay", "critical_conflict_seconds")
    if not include_jammed:
        return replay
    return max(replay, kin(candidate, "jammed", "critical_conflict_seconds"))


def write_improvement_cdf(candidates: list[dict], output: Path, include_jammed: bool) -> None:
    improvements = []
    for c in candidates:
        unsafe = unsafe_dca(c, include_jammed)
        responsive = kin(c, "responsive", "min_dca_m")
        if math.isfinite(unsafe) and math.isfinite(responsive):
            improvements.append(responsive - unsafe)
    improvements.sort()
    width, height = 820, 460
    left, top, right, bottom = 72, 38, 28, 66
    plot_w = width - left - right
    plot_h = height - top - bottom
    max_x = max([20.0] + improvements) * 1.1
    parts = svg_header(width, height)
    parts.append(f'<text x="{left}" y="24" font-family="Arial" font-size="18" font-weight="700">Responsive DCA improvement across mined conflicts</text>')
    parts.append(f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>')
    parts.append(f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>')
    tick = 0.0
    step = 5.0
    while tick <= max_x + 1e-9:
        x = left + tick / max_x * plot_w
        parts.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + plot_h}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 5}" stroke="#222"/>')
        parts.append(f'<text x="{x:.1f}" y="{top + plot_h + 22}" text-anchor="middle" font-family="Arial" font-size="11">{tick:g}</text>')
        tick += step
    for frac in [0, 0.25, 0.5, 0.75, 1.0]:
        y = top + plot_h - frac * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{frac:.2g}</text>')
    if improvements:
        n = len(improvements)
        pts = []
        for i, value in enumerate(improvements):
            x = left + value / max_x * plot_w
            y = top + plot_h - (i + 1) / n * plot_h
            pts.append(f"{x:.1f},{y:.1f}")
        parts.append(f'<polyline points="{" ".join(pts)}" fill="none" stroke="#1b9e77" stroke-width="2.8"/>')
    parts.append(f'<text x="{left + plot_w / 2}" y="{height - 18}" text-anchor="middle" font-family="Arial" font-size="13">RECAST min-DCA improvement over unsafe mode (m)</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">CDF</text>')
    parts.append("</svg>")
    output.write_text("\n".join(parts))


def write_critical_exposure_by_scenario(candidates: list[dict], output: Path, include_jammed: bool) -> None:
    width, height = 980, 520
    left, top, right, bottom = 72, 42, 28, 86
    plot_w = width - left - right
    plot_h = height - top - bottom
    modes = selected_modes(include_jammed)
    max_y = max(
        [kin(c, mode, "critical_conflict_seconds") for c in candidates for mode, _ in modes if math.isfinite(kin(c, mode, "critical_conflict_seconds"))]
        + [1.0]
    )
    max_y = max(1.0, max_y * 1.2)
    parts = svg_header(width, height)
    parts.append(f'<text x="{left}" y="26" font-family="Arial" font-size="18" font-weight="700">Critical conflict exposure by scenario</text>')
    parts.append(f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>')
    parts.append(f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>')
    tick_step = 0.5 if max_y <= 4.0 else 1.0
    tick = 0.0
    while tick <= max_y + 1e-9:
        y = top + plot_h - tick / max_y * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{tick:g}</text>')
        tick += tick_step

    group_w = plot_w / max(1, len(candidates))
    bar_w = group_w / 4.2
    for idx, candidate in enumerate(candidates):
        gx = left + idx * group_w + group_w / 2
        for j, (mode, _) in enumerate(modes):
            value = kin(candidate, mode, "critical_conflict_seconds")
            if not math.isfinite(value):
                continue
            x = gx + (j - 1) * bar_w
            h = value / max_y * plot_h
            y = top + plot_h - h
            parts.append(f'<rect x="{x - bar_w * 0.38:.1f}" y="{y:.1f}" width="{bar_w * 0.76:.1f}" height="{h:.1f}" fill="{COLORS[mode]}"/>')
        label = f"C{candidate.get('rank', idx + 1)}"
        parts.append(f'<text x="{gx:.1f}" y="{top + plot_h + 24}" text-anchor="middle" font-family="Arial" font-size="11">{html.escape(label)}</text>')
    for j, (_, label) in enumerate(modes):
        lx = left + 20 + j * 150
        ly = height - 22
        mode = modes[j][0]
        parts.append(f'<rect x="{lx}" y="{ly - 11}" width="14" height="14" fill="{COLORS[mode]}"/>')
        parts.append(f'<text x="{lx + 20}" y="{ly + 1}" font-family="Arial" font-size="12">{label}</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">critical conflict exposure (s)</text>')
    parts.append("</svg>")
    output.write_text("\n".join(parts))


def write_exposure_reduction_cdf(candidates: list[dict], output: Path, include_jammed: bool) -> None:
    reductions = []
    for c in candidates:
        unsafe = unsafe_critical_seconds(c, include_jammed)
        responsive = kin(c, "responsive", "critical_conflict_seconds")
        if math.isfinite(unsafe) and math.isfinite(responsive):
            reductions.append(unsafe - responsive)
    reductions.sort()
    width, height = 820, 460
    left, top, right, bottom = 72, 38, 28, 66
    plot_w = width - left - right
    plot_h = height - top - bottom
    max_x = max([1.0] + reductions) * 1.15
    parts = svg_header(width, height)
    parts.append(f'<text x="{left}" y="24" font-family="Arial" font-size="18" font-weight="700">Critical conflict exposure reduction</text>')
    parts.append(f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>')
    parts.append(f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>')
    step = 0.5 if max_x <= 4.0 else 1.0
    tick = 0.0
    while tick <= max_x + 1e-9:
        x = left + tick / max_x * plot_w
        parts.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + plot_h}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{x:.1f}" y1="{top + plot_h}" x2="{x:.1f}" y2="{top + plot_h + 5}" stroke="#222"/>')
        parts.append(f'<text x="{x:.1f}" y="{top + plot_h + 22}" text-anchor="middle" font-family="Arial" font-size="11">{tick:g}</text>')
        tick += step
    for frac in [0, 0.25, 0.5, 0.75, 1.0]:
        y = top + plot_h - frac * plot_h
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{frac:.2g}</text>')
    if reductions:
        n = len(reductions)
        pts = []
        for i, value in enumerate(reductions):
            x = left + value / max_x * plot_w
            y = top + plot_h - (i + 1) / n * plot_h
            pts.append(f"{x:.1f},{y:.1f}")
        parts.append(f'<polyline points="{" ".join(pts)}" fill="none" stroke="#1b9e77" stroke-width="2.8"/>')
    parts.append(f'<text x="{left + plot_w / 2}" y="{height - 18}" text-anchor="middle" font-family="Arial" font-size="13">reduction in critical conflict exposure (s)</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">CDF</text>')
    parts.append("</svg>")
    output.write_text("\n".join(parts))


def write_effect_summary(candidates: list[dict], output: Path, include_jammed: bool) -> None:
    exposure_reductions, dca_improvements = scenario_effects(candidates, include_jammed)
    metrics = [
        ("Critical exposure reduction", "seconds", exposure_reductions, "#1b9e77"),
        ("Minimum DCA improvement", "meters", dca_improvements, "#377eb8"),
    ]
    width, height = 920, 500
    left, top, right, bottom = 88, 44, 36, 82
    plot_w = width - left - right
    plot_h = height - top - bottom
    all_values = [v for _, _, values, _ in metrics for v in values if math.isfinite(v)]
    min_y = min(all_values + [0.0])
    max_y = max(all_values + [1.0])
    pad = max(0.5, (max_y - min_y) * 0.16)
    min_y -= pad
    max_y += pad
    if min_y > 0.0:
        min_y = 0.0

    def y_map(value: float) -> float:
        return top + plot_h - (value - min_y) / max(1e-9, max_y - min_y) * plot_h

    parts = svg_header(width, height)
    parts.append(f'<text x="{left}" y="26" font-family="Arial" font-size="18" font-weight="700">Scenario-level effects with 95% bootstrap CI</text>')
    parts.append(f'<line x1="{left}" y1="{top + plot_h}" x2="{left + plot_w}" y2="{top + plot_h}" stroke="#222"/>')
    parts.append(f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top + plot_h}" stroke="#222"/>')
    tick_step = 2.0 if max_y - min_y > 8.0 else 1.0
    tick = math.floor(min_y / tick_step) * tick_step
    while tick <= max_y + 1e-9:
        y = y_map(tick)
        parts.append(f'<line x1="{left}" y1="{y:.1f}" x2="{left + plot_w}" y2="{y:.1f}" stroke="#eeeeee"/>')
        parts.append(f'<line x1="{left - 5}" y1="{y:.1f}" x2="{left}" y2="{y:.1f}" stroke="#222"/>')
        parts.append(f'<text x="{left - 10}" y="{y + 4:.1f}" text-anchor="end" font-family="Arial" font-size="11">{tick:g}</text>')
        tick += tick_step
    zero_y = y_map(0.0)
    parts.append(f'<line x1="{left}" y1="{zero_y:.1f}" x2="{left + plot_w}" y2="{zero_y:.1f}" stroke="#444" stroke-dasharray="4 4"/>')
    parts.append(f'<text x="{left + plot_w - 4}" y="{zero_y - 5:.1f}" text-anchor="end" font-family="Arial" font-size="11" fill="#444">no improvement</text>')

    group_w = plot_w / len(metrics)
    for idx, (label, unit, values, color) in enumerate(metrics):
        cx = left + group_w * (idx + 0.5)
        mu, lo, hi = bootstrap_ci(values)
        failures = sum(1 for value in values if value <= 0.0)
        for j, value in enumerate(values):
            jitter = (j - (len(values) - 1) / 2.0) * min(10.0, group_w / max(8, len(values) * 2))
            fill = color if value > 0.0 else "#c62828"
            parts.append(f'<circle cx="{cx + jitter:.1f}" cy="{y_map(value):.1f}" r="4" fill="{fill}" opacity="0.68"/>')
        if math.isfinite(mu):
            parts.append(f'<line x1="{cx:.1f}" y1="{y_map(lo):.1f}" x2="{cx:.1f}" y2="{y_map(hi):.1f}" stroke="#111" stroke-width="2"/>')
            parts.append(f'<line x1="{cx - 18:.1f}" y1="{y_map(lo):.1f}" x2="{cx + 18:.1f}" y2="{y_map(lo):.1f}" stroke="#111" stroke-width="2"/>')
            parts.append(f'<line x1="{cx - 18:.1f}" y1="{y_map(hi):.1f}" x2="{cx + 18:.1f}" y2="{y_map(hi):.1f}" stroke="#111" stroke-width="2"/>')
            parts.append(f'<rect x="{cx - 26:.1f}" y="{y_map(mu) - 5:.1f}" width="52" height="10" fill="#111"/>')
            parts.append(f'<text x="{cx:.1f}" y="{y_map(hi) - 10:.1f}" text-anchor="middle" font-family="Arial" font-size="11">mean {mu:.2f}</text>')
        parts.append(f'<text x="{cx:.1f}" y="{top + plot_h + 25}" text-anchor="middle" font-family="Arial" font-size="12">{html.escape(label)}</text>')
        parts.append(f'<text x="{cx:.1f}" y="{top + plot_h + 42}" text-anchor="middle" font-family="Arial" font-size="11" fill="#555">{html.escape(unit)}; failures={failures}/{len(values)}</text>')
    parts.append(f'<text x="18" y="{top + plot_h / 2}" transform="rotate(-90 18 {top + plot_h / 2})" text-anchor="middle" font-family="Arial" font-size="13">RECAST effect vs baseline</text>')
    parts.append("</svg>")
    output.write_text("\n".join(parts))


def write_summary(candidates: list[dict], output_dir: Path, include_jammed: bool) -> None:
    rows = []
    for c in candidates:
        unsafe = metric(c, "replay", "min_distance")
        if include_jammed:
            unsafe = min(unsafe, metric(c, "jammed", "min_distance"))
        unsafe_dca_value = unsafe_dca(c, include_jammed)
        responsive = metric(c, "responsive", "min_distance")
        responsive_dca = kin(c, "responsive", "min_dca_m")
        rows.append({
            "rank": c.get("rank", ""),
            "score": round(float(c.get("score", math.nan)), 4),
            "background_vehicles": background_count(c),
            "replay_min_distance_m": metric(c, "replay", "min_distance"),
            "responsive_min_distance_m": responsive,
            "jammed_min_distance_m": metric(c, "jammed", "min_distance"),
            "responsive_improvement_m": responsive - unsafe,
            "replay_min_dca_m": kin(c, "replay", "min_dca_m"),
            "responsive_min_dca_m": responsive_dca,
            "jammed_min_dca_m": kin(c, "jammed", "min_dca_m"),
            "responsive_dca_improvement_m": responsive_dca - unsafe_dca_value,
            "replay_critical_conflict_rows": int(kin(c, "replay", "critical_conflict_rows")),
            "responsive_critical_conflict_rows": int(kin(c, "responsive", "critical_conflict_rows")),
            "jammed_critical_conflict_rows": int(kin(c, "jammed", "critical_conflict_rows")),
            "replay_critical_conflict_seconds": kin(c, "replay", "critical_conflict_seconds"),
            "responsive_critical_conflict_seconds": kin(c, "responsive", "critical_conflict_seconds"),
            "jammed_critical_conflict_seconds": kin(c, "jammed", "critical_conflict_seconds"),
            "critical_definition": f"TCA <= {CRITICAL_TCA_S:g}s and DCA <= {CRITICAL_DCA_M:g}m",
            "responsive_control": control_present(c, "responsive", "crossing_slow_down"),
            "jammed_control": control_present(c, "jammed", "crossing_slow_down"),
            "sumocfg": c.get("trial", {}).get("sumocfg", ""),
            "replay_run": c.get("runs", {}).get("replay", ""),
            "responsive_run": c.get("runs", {}).get("responsive", ""),
            "jammed_run": c.get("runs", {}).get("jammed", ""),
        })
    with (output_dir / "mined_conflict_summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def write_matlab_data(candidates: list[dict], output_dir: Path, include_jammed: bool) -> None:
    modes = selected_modes(include_jammed)

    exposure_rows = []
    for c in candidates:
        row = {
            "scenario": f"C{c.get('rank', '')}",
            "rank": c.get("rank", ""),
            "background_vehicles": background_count(c),
        }
        for mode, _ in modes:
            row[f"{mode}_critical_exposure_s"] = kin(c, mode, "critical_conflict_seconds")
            row[f"{mode}_critical_rows"] = int(kin(c, mode, "critical_conflict_rows"))
            row[f"{mode}_min_dca_m"] = kin(c, mode, "min_dca_m")
        exposure_rows.append(row)
    with (output_dir / "critical_exposure_plot_data.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(exposure_rows[0].keys()))
        writer.writeheader()
        writer.writerows(exposure_rows)

    effect_rows = []
    for c in candidates:
        unsafe_exposure = unsafe_critical_seconds(c, include_jammed)
        responsive_exposure = kin(c, "responsive", "critical_conflict_seconds")
        exposure_reduction = math.nan
        if math.isfinite(unsafe_exposure) and math.isfinite(responsive_exposure):
            exposure_reduction = unsafe_exposure - responsive_exposure

        baseline_dca = unsafe_dca(c, include_jammed)
        responsive_dca = kin(c, "responsive", "min_dca_m")
        dca_improvement = math.nan
        if math.isfinite(baseline_dca) and math.isfinite(responsive_dca):
            dca_improvement = responsive_dca - baseline_dca

        effect_rows.append({
            "scenario": f"C{c.get('rank', '')}",
            "rank": c.get("rank", ""),
            "background_vehicles": background_count(c),
            "baseline_mode": "worst_of_replay_and_jammed" if include_jammed else "replay",
            "baseline_critical_exposure_s": unsafe_exposure,
            "responsive_critical_exposure_s": responsive_exposure,
            "critical_exposure_reduction_s": exposure_reduction,
            "baseline_min_dca_m": baseline_dca,
            "responsive_min_dca_m": responsive_dca,
            "min_dca_improvement_m": dca_improvement,
            "critical_exposure_failure": bool(math.isfinite(exposure_reduction) and exposure_reduction <= 0.0),
            "min_dca_failure": bool(math.isfinite(dca_improvement) and dca_improvement <= 0.0),
        })
    with (output_dir / "scenario_effects_plot_data.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(effect_rows[0].keys()))
        writer.writeheader()
        writer.writerows(effect_rows)

    exposure_reductions, dca_improvements = scenario_effects(candidates, include_jammed)
    summary_rows = []
    for key, label, unit, values in [
        ("critical_exposure_reduction_s", "Critical exposure reduction", "seconds", exposure_reductions),
        ("min_dca_improvement_m", "Minimum DCA improvement", "meters", dca_improvements),
    ]:
        mu, lo, hi = bootstrap_ci(values)
        clean_values = [v for v in values if math.isfinite(v)]
        summary_rows.append({
            "metric": key,
            "label": label,
            "unit": unit,
            "mean": mu,
            "ci95_low": lo,
            "ci95_high": hi,
            "n": len(clean_values),
            "failure_count": sum(1 for value in clean_values if value <= 0.0),
            "failure_definition": "effect <= 0",
        })
    with (output_dir / "scenario_effect_summary.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(summary_rows[0].keys()))
        writer.writeheader()
        writer.writerows(summary_rows)

    scenario_rows = []
    for c in candidates:
        trial = c.get("trial", {})
        movement_a = trial.get("movement_a", {})
        movement_b = trial.get("movement_b", {})
        scenario_rows.append({
            "scenario": f"C{c.get('rank', '')}",
            "rank": c.get("rank", ""),
            "candidate_index": trial.get("index", ""),
            "score": c.get("score", ""),
            "background_vehicles": background_count(c),
            "depart_a_s": trial.get("depart_a", ""),
            "depart_b_s": trial.get("depart_b", ""),
            "junction": movement_a.get("junction", movement_b.get("junction", "")),
            "movement_a_from_edge": movement_a.get("from_edge", ""),
            "movement_a_to_edge": movement_a.get("to_edge", ""),
            "movement_a_route_edges": " ".join(movement_a.get("route_edges", [])),
            "movement_a_approach_angle_deg": movement_a.get("approach_angle_deg", ""),
            "movement_b_from_edge": movement_b.get("from_edge", ""),
            "movement_b_to_edge": movement_b.get("to_edge", ""),
            "movement_b_route_edges": " ".join(movement_b.get("route_edges", [])),
            "movement_b_approach_angle_deg": movement_b.get("approach_angle_deg", ""),
            "sumocfg": trial.get("sumocfg", ""),
            "replay_run": c.get("runs", {}).get("replay", ""),
            "responsive_run": c.get("runs", {}).get("responsive", ""),
            "jammed_run": c.get("runs", {}).get("jammed", ""),
            "critical_definition": f"TCA <= {CRITICAL_TCA_S:g}s and DCA <= {CRITICAL_DCA_M:g}m",
        })
    with (output_dir / "scenario_metadata.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(scenario_rows[0].keys()))
        writer.writeheader()
        writer.writerows(scenario_rows)


def write_report(candidates: list[dict], output_dir: Path, include_jammed: bool) -> None:
    exposure_reductions, improvements = scenario_effects(candidates, include_jammed)
    avg_improvement = mean(improvements)
    avg_background = sum(background_count(c) for c in candidates) / len(candidates) if candidates else 0
    avg_exposure_reduction = mean(exposure_reductions)
    exposure_failures = sum(1 for value in exposure_reductions if value <= 0.0)
    dca_failures = sum(1 for value in improvements if value <= 0.0)
    _, exp_lo, exp_hi = bootstrap_ci(exposure_reductions)
    _, dca_lo, dca_hi = bootstrap_ci(improvements)
    body = f"""<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>Mined Conflict Scenario Set</title>
  <style>
    body {{ font-family: Arial, sans-serif; margin: 28px; color: #222; }}
    img {{ max-width: 100%; border: 1px solid #ddd; margin: 10px 0 24px; }}
    .note {{ max-width: 920px; line-height: 1.45; }}
    code {{ background: #f4f4f4; padding: 1px 4px; }}
  </style>
</head>
<body>
  <h1>Mined Conflict Scenario Set</h1>
  <p class="note">This evaluation aggregates accepted mined intersection conflicts rather than a single hand-picked crossing. Each scenario includes the two focal conflict vehicles plus surrounding background traffic. RECAST is compared against non-responsive replay{'' if not include_jammed else ' and a jammed RECAST condition'}.</p>
  <p class="note">Safety severity is defined kinematically using time-to-closest-approach and distance-at-closest-approach. A critical conflict is <strong>TCA &le; {CRITICAL_TCA_S:g}s</strong> and <strong>DCA &le; {CRITICAL_DCA_M:g}m</strong>; a near conflict is <strong>TCA &le; {CRITICAL_TCA_S:g}s</strong> and <strong>DCA &le; {NEAR_DCA_M:g}m</strong>.</p>
  <p class="note"><strong>Accepted scenarios:</strong> {len(candidates)}. <strong>Average background vehicles:</strong> {avg_background:.1f}. <strong>Average critical-exposure reduction:</strong> {avg_exposure_reduction:.2f} s (95% bootstrap CI {exp_lo:.2f}--{exp_hi:.2f}; failures {exposure_failures}/{len(exposure_reductions)}). <strong>Average responsive min-DCA improvement:</strong> {avg_improvement:.2f} m (95% bootstrap CI {dca_lo:.2f}--{dca_hi:.2f}; failures {dca_failures}/{len(improvements)}).</p>
  <h2>Figures</h2>
  <img src="effect_summary_with_ci.svg" alt="effect summary with confidence intervals">
  <img src="critical_exposure_by_scenario.svg" alt="critical conflict exposure by scenario">
  <img src="critical_exposure_reduction_cdf.svg" alt="critical exposure reduction CDF">
  <img src="min_dca_by_scenario.svg" alt="minimum DCA by scenario">
  <img src="responsive_dca_improvement_cdf.svg" alt="responsive DCA improvement CDF">
  <p class="note">Scenario-level details are in <code>mined_conflict_summary.csv</code>.</p>
  <p class="note">MATLAB-ready plot data are in <code>critical_exposure_plot_data.csv</code>,
  <code>scenario_effects_plot_data.csv</code>, and <code>scenario_effect_summary.csv</code>;
  scenario metadata are in <code>scenario_metadata.csv</code>.</p>
</body>
</html>
"""
    (output_dir / "mined_conflict_report.html").write_text(body)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidates", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--top", type=int, default=0, help="Optionally limit to the top N candidates.")
    parser.add_argument("--no-jammed", action="store_true", help="Generate replay-vs-RECAST plots without the jammed series.")
    args = parser.parse_args()

    candidates = [enrich_candidate(candidate) for candidate in json.loads(args.candidates.read_text())]
    if args.top > 0:
        candidates = candidates[: args.top]
    if not candidates:
        raise SystemExit("No candidates to analyze.")
    include_jammed = not args.no_jammed

    args.output_dir.mkdir(parents=True, exist_ok=True)
    write_summary(candidates, args.output_dir, include_jammed)
    write_matlab_data(candidates, args.output_dir, include_jammed)
    write_effect_summary(candidates, args.output_dir / "effect_summary_with_ci.svg", include_jammed)
    write_critical_exposure_by_scenario(candidates, args.output_dir / "critical_exposure_by_scenario.svg", include_jammed)
    write_exposure_reduction_cdf(candidates, args.output_dir / "critical_exposure_reduction_cdf.svg", include_jammed)
    write_min_dca_by_scenario(candidates, args.output_dir / "min_dca_by_scenario.svg", include_jammed)
    write_improvement_cdf(candidates, args.output_dir / "responsive_dca_improvement_cdf.svg", include_jammed)
    write_report(candidates, args.output_dir, include_jammed)
    print(f"Wrote: {args.output_dir / 'mined_conflict_report.html'}")
    print(f"Wrote: {args.output_dir / 'mined_conflict_summary.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
