#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Run a batch of digital-twin experiments from a TOML spec and aggregate results.

Usage:
    python3 experiments/run_experiments.py experiments/specs/smoke.toml [--jobs N] [--force] [--dry-run]

A spec describes one experiment: a base configuration file, flags applied to
every run, optional named variants (e.g., ablation arms), a cartesian sweep over
flag values, and the seeds to repeat each combination with. See
experiments/README.md for the format.

Outputs (under <output>/<name>/ by default results/experiments/<name>/):
    runs/<variant>/<sweep point>/seed_<n>/   one directory per run (app outputs + run.log)
    runs.csv                                 one row per run: parameters + metrics
    summary.csv                              per variant/sweep point: mean, std, 95% CI over seeds
    spec.toml                                copy of the spec that produced the results

Completed runs (those with a metadata.csv) are skipped on re-invocation unless
--force is given, so an interrupted batch can be resumed.
"""

from __future__ import annotations

import argparse
import bisect
import concurrent.futures
import csv
import glob
import hashlib
import itertools
import math
import os
import shutil
import statistics
import subprocess
import sys
import time
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

# Two-sided 95% Student-t critical values by degrees of freedom (normal beyond 30).
T95 = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306,
    9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145, 15: 2.131,
    16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093, 20: 2.086, 21: 2.080, 22: 2.074,
    23: 2.069, 24: 2.064, 25: 2.060, 26: 2.056, 27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
}

CHI2_2DOF_95 = 5.991  # 95% bound for NIS of 2-D position measurements


# --------------------------------------------------------------------------- spec


@dataclass
class Run:
    variant: str
    point: dict[str, object]
    seed: int
    flags: dict[str, object]
    directory: Path
    config: Path = Path()
    scenario: str = ""
    app: Path | None = None  # overrides the spec's app (a variant's `app`)

    @property
    def app_seed(self) -> int:
        """Seed passed to the simulator.

        In a scenario set, each (scenario, seed) gets its own derived seed so
        random draws keyed by vehicle ID (driver reactions, V2X equipment)
        are independent across scenarios. Every arm and sweep point still
        uses the same seed for a given scenario and seed index, so runs stay
        paired. Single-config experiments use the seed as given.
        """
        if not self.scenario:
            return self.seed
        digest = hashlib.sha256(f"{self.scenario}:{self.seed}".encode()).hexdigest()
        return int(digest[:8], 16) % 2_000_000_000 + 1

    @property
    def point_label(self) -> str:
        if not self.point:
            return "base"
        return "__".join(f"{key}={format_value(value)}" for key, value in self.point.items())


@dataclass
class Spec:
    name: str
    configs: list[tuple[str, Path]]
    app: Path
    seeds: list[int]
    duration_ms: int | None
    pair: tuple[int, int] | None
    base: dict[str, object]
    variants: list[tuple[str, dict[str, object], Path | None]]
    sweep: dict[str, list[object]]
    output: Path
    source: Path
    runs: list[Run] = field(default_factory=list)


def format_value(value: object) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def find_app(explicit: str | None) -> Path:
    """Locate the app binary, preferring optimized builds."""
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get("CVDT_APP"):
        candidates.append(Path(os.environ["CVDT_APP"]))
    for pattern in ("cmake-build-release", "build-release", "build", "cmake-build-relwithdebinfo", "cmake-build-*"):
        for build_dir in sorted(REPO_ROOT.glob(pattern)):
            candidates.extend([build_dir / "app", build_dir / "app" / "app"])
    for candidate in candidates:
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate.resolve()
    raise SystemExit(
        "Could not find the `app` executable. Build it (Release is recommended):\n"
        "  cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app\n"
        "or set `app` in the spec / the CVDT_APP environment variable."
    )


def load_spec(path: Path, output_root: Path | None, seed_count: int | None = None) -> Spec:
    with path.open("rb") as f:
        raw = tomllib.load(f)

    def resolve(value: str) -> Path:
        p = Path(value)
        return p if p.is_absolute() else (path.parent / p).resolve()

    name = raw.get("name") or path.stem
    seeds_raw = raw.get("seeds", [1])
    if isinstance(seeds_raw, dict):
        seeds = list(range(int(seeds_raw.get("start", 1)), int(seeds_raw.get("start", 1)) + int(seeds_raw["count"])))
    else:
        seeds = [int(s) for s in seeds_raw]
    if seed_count is not None:
        # Quick runs: keep the first N of the spec's seeds, so a later full run reuses them.
        if not 1 <= seed_count <= len(seeds):
            raise SystemExit(f"--seeds must be between 1 and {len(seeds)} for this spec")
        seeds = seeds[:seed_count]

    def variant_app(v: dict) -> Path | None:
        # Unlike the spec's app, a variant's app must exist as given: falling
        # back to a build directory would silently run the wrong program.
        if not v.get("app"):
            return None
        app = resolve(v["app"])
        if not (app.is_file() and os.access(app, os.X_OK)):
            raise SystemExit(f"variant {v['name']}: app {app} is not an executable file")
        return app

    variants = [(v["name"], dict(v.get("flags", {})), variant_app(v))
                for v in raw.get("variants", [])] or [("default", {}, None)]
    sweep = {key: list(values) for key, values in raw.get("sweep", {}).items()}
    for key, values in sweep.items():
        if not values:
            raise SystemExit(f"sweep axis '{key}' has no values")

    # One config, or a scenario set: `configs` is a list of paths/globs (relative
    # to the spec). Each scenario is labeled by its config's directory name.
    configs: list[tuple[str, Path]] = []
    if "configs" in raw:
        entries = raw["configs"] if isinstance(raw["configs"], list) else [raw["configs"]]
        for entry in entries:
            pattern = entry if Path(entry).is_absolute() else str(path.parent / entry)
            matches = sorted(Path(m) for m in glob.glob(pattern)) if any(c in entry for c in "*?[") else [resolve(entry)]
            for match in matches:
                configs.append((match.resolve().parent.name, match.resolve()))
        if not configs:
            raise SystemExit(f"no config files matched {raw['configs']}")
    else:
        configs.append(("", resolve(raw["config"])))
    labels = [label for label, _ in configs]
    if len(configs) > 1 and len(set(labels)) != len(labels):
        raise SystemExit("scenario configs must live in distinctly named directories")

    output = (output_root or REPO_ROOT / "results" / "experiments") / name
    spec = Spec(
        name=name,
        configs=configs,
        app=find_app(str(resolve(raw["app"])) if raw.get("app") else None),
        seeds=seeds,
        duration_ms=raw.get("duration_ms"),
        pair=tuple(raw["pair"]) if "pair" in raw else None,
        base=dict(raw.get("base", {})),
        variants=variants,
        sweep=sweep,
        output=output,
        source=path,
    )
    for _, config in spec.configs:
        if not config.exists():
            raise SystemExit(f"config file not found: {config}")

    axes = list(sweep.items())
    points = [dict(zip([k for k, _ in axes], combo)) for combo in itertools.product(*[v for _, v in axes])] or [{}]
    for scenario, config in spec.configs:
        for variant, variant_flags, variant_app in variants:
            for point in points:
                for seed in seeds:
                    flags = {**spec.base, **variant_flags, **point}
                    run = Run(variant=variant, point=point, seed=seed, flags=flags, directory=Path(),
                              config=config, scenario=scenario, app=variant_app)
                    base = output / "runs" / scenario if scenario else output / "runs"
                    run.directory = base / variant / run.point_label / f"seed_{seed}"
                    spec.runs.append(run)
    return spec


# --------------------------------------------------------------------------- running


def command_for(spec: Spec, run: Run) -> list[str]:
    cmd = [str(run.app or spec.app), "--path", str(run.config), "--seed", str(run.app_seed)]
    if spec.duration_ms is not None:
        cmd += ["-t", str(spec.duration_ms)]
    for key, value in run.flags.items():
        flag = key if key.startswith("-") else f"--{key}"
        if isinstance(value, bool):
            if value:
                cmd.append(flag)
        else:
            cmd += [flag, format_value(value)]
    cmd += ["--results-root", str(run.directory), "--run-name", "run"]
    return cmd


def result_dir(run: Run) -> Path | None:
    """The app writes into <results-root>/<timestamp>_run; return the newest one that finished."""
    if not run.directory.exists():
        return None
    finished = sorted(d for d in run.directory.iterdir() if d.is_dir() and (d / "metadata.csv").exists())
    return finished[-1] if finished else None


def execute(spec: Spec, run: Run, force: bool) -> tuple[Run, str]:
    if not force and result_dir(run) is not None:
        return run, "skipped"
    if run.directory.exists():
        shutil.rmtree(run.directory)
    run.directory.mkdir(parents=True)
    cmd = command_for(spec, run)
    with (run.directory / "run.log").open("w") as log:
        log.write(" ".join(cmd) + "\n\n")
        log.flush()
        # Run from the run directory so stray files (runtime logs) stay with the run.
        completed = subprocess.run(cmd, cwd=run.directory, stdout=log, stderr=subprocess.STDOUT)
    if completed.returncode != 0 or result_dir(run) is None:
        return run, f"FAILED (exit {completed.returncode}; see {run.directory / 'run.log'})"
    return run, "ok"


# --------------------------------------------------------------------------- metrics


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="") as f:
        return list(csv.DictReader(line for line in f if line.strip() and not line.startswith("#")))


def quantile(values: list[float], q: float) -> float:
    if not values:
        return math.nan
    ordered = sorted(values)
    return ordered[int(q * (len(ordered) - 1))]


def _crossing_times(path_a: list[tuple[float, float, float]],
                    path_b: list[tuple[float, float, float]]) -> list[tuple[float, float]]:
    """(time a, time b) at each point where the two polylines intersect, by linear interpolation."""
    out = []
    for (ta0, xa0, ya0), (ta1, xa1, ya1) in zip(path_a, path_a[1:]):
        dax, day = xa1 - xa0, ya1 - ya0
        if dax == 0.0 and day == 0.0:
            continue
        for (tb0, xb0, yb0), (tb1, xb1, yb1) in zip(path_b, path_b[1:]):
            dbx, dby = xb1 - xb0, yb1 - yb0
            denom = dax * dby - day * dbx
            if abs(denom) < 1e-12:
                continue
            ex, ey = xb0 - xa0, yb0 - ya0
            u = (ex * dby - ey * dbx) / denom
            v = (ex * day - ey * dax) / denom
            if 0.0 <= u <= 1.0 and 0.0 <= v <= 1.0:
                out.append((ta0 + u * (ta1 - ta0), tb0 + v * (tb1 - tb0)))
    return out


def post_encroachment_time(by_time: dict[str, dict[int, dict[str, str]]], a_id: int, b_id: int) -> float:
    paths: dict[int, list[tuple[float, float, float]]] = {a_id: [], b_id: []}
    for time_key in sorted(by_time, key=float):
        for vid in (a_id, b_id):
            row = by_time[time_key].get(vid)
            if row is not None:
                paths[vid].append((float(time_key), float(row["sim_x"]), float(row["sim_y"])))
    if len(paths[a_id]) < 2 or len(paths[b_id]) < 2:
        return math.nan
    crossings = _crossing_times(paths[a_id], paths[b_id])
    return min((abs(ta - tb) for ta, tb in crossings), default=math.nan)


def pair_metrics(directory: Path, pair: tuple[int, int], tca_limit: float = 4.0, dca_limit: float = 8.0) -> dict[str, float]:
    """Metrics for one designated vehicle pair (e.g., the two vehicles of a mined conflict).

    pair_min_distance: closest separation while at least one is moving and their
        headings cross (35-145 degrees), as in scripts/mine_intersection_conflict.py.
    pair_min_dca / pair_min_tca: smallest predicted distance/time at closest approach
        among safety_events rows for the pair with 0 <= TCA <= tca_limit.
    pair_critical_exposure_s: time the pair spends with TCA <= tca_limit and DCA <= dca_limit.
    pair_critical_tca: smallest TCA while in that critical region, or tca_limit if the pair never
        enters it; larger means the pair gets more time before a predicted conflict.
    pair_collision: 1 if the backend reported a collision between the two.
    pair_pet: post-encroachment time, the gap between the two vehicles passing the point
        where their paths cross (near 0 for a collision); NaN when the paths never cross
        (a merge, or one vehicle stopped short of the crossing point).
    """
    a_id, b_id = pair
    out: dict[str, float] = {}
    by_time: dict[str, dict[int, dict[str, str]]] = {}
    for row in read_csv(directory / "trajectories.csv"):
        vid = int(row["vehicle_id"])
        if vid in pair:
            by_time.setdefault(row["time"], {})[vid] = row
    best = math.inf
    for vehicles in by_time.values():
        if a_id not in vehicles or b_id not in vehicles:
            continue
        a, b = vehicles[a_id], vehicles[b_id]
        if max(float(a["speed"]), float(b["speed"])) < 1.0:
            continue
        crossing = abs((float(a["heading"]) - float(b["heading"]) + 180.0) % 360.0 - 180.0)
        if crossing < 35.0 or crossing > 145.0:
            continue
        best = min(best, math.hypot(float(a["sim_x"]) - float(b["sim_x"]), float(a["sim_y"]) - float(b["sim_y"])))
    out["pair_min_distance"] = best if math.isfinite(best) else math.nan
    out["pair_pet"] = post_encroachment_time(by_time, a_id, b_id)

    rows = [r for r in read_csv(directory / "safety_events.csv")
            if {int(r["ego_id"]), int(r["other_id"])} == {a_id, b_id}]
    times = sorted({float(r["time"]) for r in rows})
    interval = min((t1 - t0 for t0, t1 in zip(times, times[1:]) if t1 > t0), default=0.0)
    approaching = [r for r in rows if 0.0 <= float(r["tca_s"]) <= tca_limit and float(r["dca_m"]) >= 0.0]
    out["pair_min_dca"] = min((float(r["dca_m"]) for r in approaching), default=math.nan)
    out["pair_min_tca"] = min((float(r["tca_s"]) for r in approaching), default=math.nan)
    critical = [r for r in approaching if float(r["dca_m"]) <= dca_limit]
    out["pair_critical_exposure_s"] = interval * len(critical)
    out["pair_critical_tca"] = min((float(r["tca_s"]) for r in critical), default=tca_limit)

    collisions = directory / "collisions.csv"
    out["pair_collision"] = float(collisions.exists() and any(
        {int(r["collider_id"]), int(r["victim_id"])} == {a_id, b_id} for r in read_csv(collisions)))
    return out


def history_errors(history_path: Path, kf_path: Path) -> list[float]:
    """Position error of the reconstructed history (timeline KF with --history-log).

    history_estimates.csv holds each timeline posterior once late measurements can no
    longer revise it. The final estimate at a kf_results.csv log time t is the latest
    finalized posterior at or before t, propagated to t at constant velocity; its error
    is taken against the logged true position. A filter that never revises its history
    has history error equal to its logged pos_error.
    """
    if not history_path.exists():
        return []
    states: dict[str, list[tuple[float, float, float, float, float]]] = {}
    for r in read_csv(history_path):
        states.setdefault(r["vehicle_id"], []).append(
            (float(r["time"]), float(r["est_x"]), float(r["est_y"]), float(r["est_vx"]), float(r["est_vy"])))
    times: dict[str, list[float]] = {}
    for vid, rows in states.items():
        rows.sort()
        times[vid] = [row[0] for row in rows]
    errors = []
    for r in read_csv(kf_path):
        vid = r["vehicle_id"]
        if vid not in states:
            continue
        t = float(r["time"])
        i = bisect.bisect_right(times[vid], t + 1e-9) - 1
        if i < 0:
            continue
        tk, x, y, vx, vy = states[vid][i]
        dt = t - tk
        errors.append(math.hypot(x + vx * dt - float(r["true_x"]), y + vy * dt - float(r["true_y"])))
    return errors


def run_metrics(directory: Path, pair: tuple[int, int] | None = None) -> dict[str, float]:
    """Per-run metrics. Extend here as the simulator gains new outputs."""
    metrics: dict[str, float] = {}
    if pair is not None:
        metrics.update(pair_metrics(directory, pair))

    for row in read_csv(directory / "metadata.csv"):
        try:
            metrics[f"meta.{row['parameter']}"] = float(row["value"])
        except (TypeError, ValueError):
            pass

    attempts = metrics.get("meta.v2v_delivery_attempts", 0.0)
    if attempts:
        metrics["v2v_delivery_ratio"] = metrics.get("meta.v2v_delivery_successes", 0.0) / attempts

    # Rates per vehicle-hour make arms with different traffic volumes comparable.
    vehicle_hours = metrics.get("meta.vehicle_seconds", 0.0) / 3600.0
    if vehicle_hours > 0:
        for key in ("emergency_brake_events", "collisions", "hazard_onsets", "alerts_issued", "alert_brakes"):
            if f"meta.{key}" in metrics:
                metrics[f"{key}_per_veh_hour"] = metrics[f"meta.{key}"] / vehicle_hours
        if "meta.critical_exposure_s" in metrics:
            metrics["critical_exposure_s_per_veh_hour"] = metrics["meta.critical_exposure_s"] / vehicle_hours

    nis_path = directory / "nis_events.csv"
    if nis_path.exists():
        rows = read_csv(nis_path)
        nis = [float(r["nis"]) for r in rows]
        err = [float(r["pos_error"]) for r in rows]
        if nis:
            metrics["nis_median"] = quantile(nis, 0.5)
            metrics["nis_within_chi2_95"] = sum(v <= CHI2_2DOF_95 for v in nis) / len(nis)
            metrics["update_pos_error_p50"] = quantile(err, 0.5)
            metrics["update_pos_error_p90"] = quantile(err, 0.9)

    kf_path = directory / "kf_results.csv"
    if kf_path.exists():
        errors = [float(r["pos_error"]) for r in read_csv(kf_path)]
        if errors:
            metrics["pos_rmse"] = math.sqrt(sum(e * e for e in errors) / len(errors))
            metrics["pos_error_p50"] = quantile(errors, 0.5)
            metrics["pos_error_p90"] = quantile(errors, 0.9)
        vel_errors = [float(r["vel_error"]) for r in read_csv(kf_path) if r.get("vel_error", "") != ""]
        if vel_errors:
            metrics["vel_error_p50"] = quantile(vel_errors, 0.5)
            metrics["vel_error_p90"] = quantile(vel_errors, 0.9)
        history = history_errors(directory / "history_estimates.csv", kf_path)
        if history:
            metrics["history_pos_error_p50"] = quantile(history, 0.5)
            metrics["history_pos_error_p90"] = quantile(history, 0.9)

    control_path = directory / "control_events.csv"
    if control_path.exists():
        rows = read_csv(control_path)
        brakes = [r for r in rows if "slow_down" in r["type"] and not r["type"].startswith("release")]
        metrics["brake_commands"] = len(brakes)
        metrics["braking_vehicles"] = len({r["vehicle_id"] for r in brakes})
        metrics.update(maneuver_metrics(directory, rows))

    return metrics


# Estimator samples within this long after a random maneuver ends still count as "during" it,
# since the filter needs a few measurements to recover.
MANEUVER_RECOVERY_S = 1.0


def maneuver_metrics(directory: Path, control_rows: list[dict[str, str]]) -> dict[str, float]:
    """Estimator error and NIS restricted to random-maneuver windows (--maneuver-rate)."""
    windows: dict[str, list[tuple[float, float]]] = {}
    for r in control_rows:
        if r["type"] == "maneuver_slow_down" and r["successful"] in ("1", "true"):
            start = float(r["time"])
            windows.setdefault(r["vehicle_id"], []).append(
                (start, start + float(r["duration_seconds"]) + MANEUVER_RECOVERY_S))
    if not windows:
        return {}

    def inside(row: dict[str, str]) -> bool:
        t = float(row["time"])
        return any(a <= t <= b for a, b in windows.get(row["vehicle_id"], ()))

    out: dict[str, float] = {}
    kf_path = directory / "kf_results.csv"
    if kf_path.exists():
        errors = [float(r["pos_error"]) for r in read_csv(kf_path) if inside(r)]
        if errors:
            out["maneuver_pos_error_p50"] = quantile(errors, 0.5)
            out["maneuver_pos_error_p90"] = quantile(errors, 0.9)
    nis_path = directory / "nis_events.csv"
    if nis_path.exists():
        nis = [float(r["nis"]) for r in read_csv(nis_path) if inside(r)]
        if nis:
            out["maneuver_nis_within_chi2_95"] = sum(v <= CHI2_2DOF_95 for v in nis) / len(nis)
    return out


def ci95(values: list[float]) -> tuple[float, float, float]:
    """Mean, standard deviation, and half-width of the 95% CI of the mean."""
    n = len(values)
    mean = statistics.fmean(values)
    if n < 2:
        return mean, math.nan, math.nan
    std = statistics.stdev(values)
    t = T95.get(n - 1, 1.96)
    return mean, std, t * std / math.sqrt(n)


def aggregate(spec: Spec) -> None:
    rows = []
    for run in spec.runs:
        directory = result_dir(run)
        if directory is None:
            continue
        rows.append({
            "scenario": run.scenario,
            "variant": run.variant,
            **{f"param.{k}": format_value(v) for k, v in run.point.items()},
            "seed": run.seed,
            "app_seed": run.app_seed,
            "result_dir": str(directory.relative_to(spec.output)),
            **run_metrics(directory, spec.pair),
        })
    if not rows:
        print("No completed runs to aggregate.")
        return

    metric_keys = sorted({k for r in rows for k in r
                          if k not in ("scenario", "variant", "seed", "app_seed", "result_dir")
                          and not k.startswith("param.")})
    param_keys = [f"param.{k}" for k in spec.sweep]
    header = ["scenario", "variant", *param_keys, "seed", "app_seed", "result_dir", *metric_keys]
    with (spec.output / "runs.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=header, restval="")
        writer.writeheader()
        writer.writerows(rows)

    def write_summary(path: Path, group_fields: list[str]) -> int:
        groups: dict[tuple, list[dict]] = {}
        for row in rows:
            groups.setdefault(tuple(row.get(k, "") for k in group_fields), []).append(row)
        summary_header = [*group_fields, "n"]
        for key in metric_keys:
            summary_header += [f"{key}.mean", f"{key}.std", f"{key}.ci95"]
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(summary_header)
            for group_key, group_rows in groups.items():
                line = [*group_key, len(group_rows)]
                for key in metric_keys:
                    values = [r[key] for r in group_rows
                              if isinstance(r.get(key), (int, float)) and not math.isnan(r[key])]
                    line += list(ci95(values)) if values else [math.nan] * 3
                writer.writerow(line)
        return len(groups)

    n_groups = write_summary(spec.output / "summary.csv", ["scenario", "variant", *param_keys])
    print(f"Wrote {spec.output / 'runs.csv'} ({len(rows)} runs) and {spec.output / 'summary.csv'} ({n_groups} groups)")
    if len(spec.configs) > 1:
        # Pooled over scenarios and seeds: one row per variant/sweep point.
        n_pooled = write_summary(spec.output / "summary_pooled.csv", ["variant", *param_keys])
        print(f"Wrote {spec.output / 'summary_pooled.csv'} ({n_pooled} groups, pooled over {len(spec.configs)} scenarios)")


# --------------------------------------------------------------------------- main


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("spec", type=Path)
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel runs (default: CPU count)")
    parser.add_argument("--force", action="store_true", help="re-run completed runs")
    parser.add_argument("--dry-run", action="store_true", help="print commands without running")
    parser.add_argument("--aggregate-only", action="store_true", help="only rebuild runs.csv/summary.csv")
    parser.add_argument("--output", type=Path, help="output root (default: results/experiments)")
    parser.add_argument("--seeds", type=int, help="run only the first N of the spec's seeds (quick check)")
    args = parser.parse_args()

    spec = load_spec(args.spec.resolve(), args.output.resolve() if args.output else None, args.seeds)
    print(f"Experiment '{spec.name}': {len(spec.runs)} runs ({len(spec.configs)} scenario(s) x "
          f"{len(spec.variants)} variants x {max(1, math.prod(len(v) for v in spec.sweep.values()))} points x {len(spec.seeds)} seeds)")
    print(f"App: {spec.app}")

    if args.dry_run:
        for run in spec.runs:
            print(" ".join(command_for(spec, run)))
        return 0

    spec.output.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(spec.source, spec.output / "spec.toml")

    failures = 0
    if not args.aggregate_only:
        start = time.monotonic()
        with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
            futures = [pool.submit(execute, spec, run, args.force) for run in spec.runs]
            for done, future in enumerate(concurrent.futures.as_completed(futures), start=1):
                run, status = future.result()
                failures += status.startswith("FAILED")
                print(f"[{done}/{len(spec.runs)}] {run.variant}/{run.point_label}/seed_{run.seed}: {status}", flush=True)
        print(f"Finished in {time.monotonic() - start:.1f} s with {failures} failure(s)")

    aggregate(spec)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
