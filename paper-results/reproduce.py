#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Run the paper-results experiments and report them next to the published numbers.

Targets (paper section -> spec in paper-results/specs/):

  table2    Table 2, Sec. 6.1.3   CTC-KFF rollback ablation           table2_ctckff_ablation.toml
  stress    Sec. 6.1.3            CTC-KFF heavy-tail / maneuver tests  ctckff_stress.toml
  table3    Table 3, Sec. 6.2.3   sensitivity of the V2V benefit       table3_sensitivity.toml
  fig11-12  Figs. 11-12, 6.2.2    responsive vs. trace replay          fig11_12_responsive_vs_replay.toml

Not part of the evaluated results (run only when named explicitly; see paper-results/README.md):

  nysdot    Sec. 6.2.1            urban emergency braking / TTC        nysdot_urban.toml

Each target runs its spec with experiments/run_experiments.py (completed runs are reused, so an
interrupted batch resumes) and then writes <out>/<target>.md with our numbers beside the paper's.

Usage:
    python3 paper-results/reproduce.py                 # all evaluated targets, full size
    python3 paper-results/reproduce.py table2 stress   # selected targets
    python3 paper-results/reproduce.py --quick         # few seeds per target, minutes instead of an hour
    python3 paper-results/reproduce.py --report-only   # rebuild the reports from existing results

Only the Python standard library is needed. The fig11-12 target also needs `tectonic` on PATH to
compile the figure PDFs (the Docker image includes it).
"""

from __future__ import annotations

import argparse
import csv
import gzip
import math
import os
import re
import shutil
import statistics
import subprocess
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO / "experiments"))
sys.path.insert(0, str(REPO / "tools"))
from run_experiments import T95, read_csv  # noqa: E402
from make_paper_tables import history, num, scenario_means, scenario_pet  # noqa: E402


# --------------------------------------------------------------------------- helpers

IN_DOCKER = os.environ.get("RECAST_DOCKER") == "1"


def shown(path: Path) -> str:
    """Path as the user should look for it: relative to the repository root when inside it, which in the
    Docker image (repository at /recast) is also where it appears on the host through the documented mount."""
    return str(path.relative_to(REPO)) if path.is_relative_to(REPO) else str(path)


def is_mounted(path: Path) -> bool:
    """Whether path is on a bind mount or volume (and so outlives the container), from /proc/self/mountinfo."""
    try:
        points = [Path(line.split()[4]) for line in Path("/proc/self/mountinfo").read_text().splitlines()]
    except OSError:
        return False
    return any(point != Path("/") and (path == point or path.is_relative_to(point)) for point in points)


def where_note(out: Path) -> str:
    if not IN_DOCKER:
        return ""
    if not is_mounted(out):
        return (f"   (these are inside the container under {out} and are deleted when it exits;\n"
                f"    copy them out with `docker cp` first, or rerun with the `-v` mount shown above)\n")
    return (f"   (paths are relative to the repository on your machine: the container writes to {out},\n"
            f"    which the documented `docker run -v` command maps to paper-results/out in your clone)\n")


def outputs_message(name: str, target: "Target", out: Path) -> str:
    results = out / target.spec
    lines = [f"== {name} finished. Outputs:",
             f"   report (our values beside the paper's): {shown(out / f'{name}.md')}",
             f"   per-run data: {shown(results)}/ (runs.csv: one row per run; summary.csv: per-variant "
             f"statistics; runs/: each run's output files)"]
    if name == "fig11-12":
        lines.append(f"   figures: {shown(results / 'figures')}/ (fig11_separation.pdf, fig12_improvement.pdf, "
                     f"their .tex/.dat sources, per_scenario.csv)")
    return "\n".join(lines) + "\n" + where_note(out)


def mean(values) -> float:
    values = [v for v in values if math.isfinite(v)]
    return statistics.fmean(values) if values else math.nan


def mean_ci(values) -> tuple[float, float]:
    values = [v for v in values if math.isfinite(v)]
    if len(values) < 2:
        return (values[0] if values else math.nan), math.nan
    return statistics.fmean(values), T95.get(len(values) - 1, 1.96) * statistics.stdev(values) / math.sqrt(len(values))


def f(value: float, digits: int = 1, pct: bool = False) -> str:
    if not math.isfinite(value):
        return "–"
    return f"{value * 100:.{digits}f}%" if pct else f"{value:.{digits}f}"


def pm(m: float, ci: float, digits: int = 1) -> str:
    return f(m, digits) if not math.isfinite(ci) else f"{f(m, digits)} ± {f(ci, digits)}"


def table(header: list[str], rows: list[list[str]]) -> list[str]:
    lines = ["| " + " | ".join(header) + " |", "|" + "|".join("---" for _ in header) + "|"]
    lines += ["| " + " | ".join(row) + " |" for row in rows]
    return lines


def load_runs(results: Path) -> list[dict[str, str]]:
    path = results / "runs.csv"
    if not path.exists():
        raise SystemExit(f"missing {path}; run this target without --report-only first")
    return read_csv(path)


def by(rows, *keys) -> dict[tuple, list[dict[str, str]]]:
    out = defaultdict(list)
    for r in rows:
        out[tuple(r.get(k, "") for k in keys)].append(r)
    return out


def seed_count(rows) -> int:
    return len({r["seed"] for r in rows})


# --------------------------------------------------------------------------- Table 2 and stress

METHODS = (("arrival_time_kf", "Arrival-Time"), ("compensated_kf", "No Rollback"), ("ctc_kff", "CTC-KFF"))

# Table 2 of the paper: metric -> (arrival-time, no rollback, CTC-KFF) per d_max.
PAPER_TABLE2 = {
    "500": {"nis": (0.89, 0.98, 0.97), "ep": (7.6, 4.2, 4.0), "eh": (7.6, 4.2, 2.5), "ev": (6.8, 6.4, 5.9)},
    "3000": {"nis": (0.42, 1.00, 0.98), "ep": (40.6, 7.5, 7.7), "eh": (40.6, 7.5, 2.6), "ev": (25.4, 7.8, 7.2)},
    "10000": {"nis": (0.23, 0.99, 0.98), "ep": (126.4, 19.6, 13.5), "eh": (126.4, 19.6, 2.7), "ev": (78.1, 12.3, 9.2)},
}
KF_METRICS = (("nis", "NIS (frac. ≤ χ²₀.₉₅)", 2, lambda r: num(r["nis_within_chi2_95"])),
              ("ep", "e_p p90 (m)", 1, lambda r: num(r["pos_error_p90"])),
              ("eh", "e_h p90 (m)", 1, history),
              ("ev", "e_v p90 (m/s)", 1, lambda r: num(r["vel_error_p90"])))


def report_table2(results: Path) -> list[str]:
    rows = load_runs(results)
    g = by(rows, "variant", "param.delay-max")
    body = []
    for delay, paper in PAPER_TABLE2.items():
        for j, (key, label, digits, value) in enumerate(KF_METRICS):
            cells = [f"{f(mean(value(r) for r in g.get((m, delay), [])), digits)} ({paper[key][i]:.{digits}f})"
                     for i, (m, _) in enumerate(METHODS)]
            body.append([f"{int(delay) / 1000:g} s" if j == 0 else "", label, *cells])
    return [
        "# Table 2: CTC-KFF ablation",
        "",
        f"Fixture SUMO scenario, 120 s, delays U[0.05, d_max] s, 10% loss, {seed_count(rows)} seeds. "
        "Cells are **ours (paper)**; errors are 90th percentiles against SUMO ground truth, "
        "e_h is the reconstructed history (equal to e_p for filters that never revise past states).",
        "",
        *table(["d_max", "Metric", *(label for _, label in METHODS)], body),
    ]


STRESS_NOISE = (("0", "Gaussian"), ("5", "Student-t ν=5"), ("3", "Student-t ν=3"))


def report_stress(results: Path) -> list[str]:
    rows = load_runs(results)
    g = by(rows, "variant", "param.measurement-noise-dof", "param.maneuver-rate")
    body = []
    for method, label in METHODS:
        for i, (dof, noise) in enumerate(STRESS_NOISE):
            plain, man = g.get((method, dof, "0"), []), g.get((method, dof, "2"), [])
            body.append([label if i == 0 else "", noise,
                         f(mean(num(r["nis_within_chi2_95"]) for r in plain), 2),
                         f(mean(num(r["pos_error_p90"]) for r in plain)),
                         f(mean(history(r) for r in plain)),
                         f(mean(num(r["nis_within_chi2_95"]) for r in man), 2),
                         f(mean(history(r) for r in man)),
                         f(mean(num(r["maneuver_pos_error_p90"]) for r in man))])
    ctc = [r for r in rows if r["variant"] == "ctc_kff" and (r["param.measurement-noise-dof"] == "3" or r["param.maneuver-rate"] == "2")]
    ctc_cells = by(ctc, "param.measurement-noise-dof", "param.maneuver-rate").values()
    eh = [mean(history(r) for r in cell) for cell in ctc_cells]
    nis = [mean(num(r["nis_within_chi2_95"]) for r in cell) for cell in ctc_cells]
    return [
        "# CTC-KFF stress tests",
        "",
        f"Table 2 setting at d_max = 10 s and 10% loss, {seed_count(rows)} seeds. Measurement noise keeps a 2 m standard "
        "deviation; maneuvers are random hard braking at 6 m/s² for 2 s, twice per vehicle-minute. "
        "e_p^m is e_p inside maneuver windows (brake onset to 1 s after release).",
        "",
        *table(["Method", "Noise", "NIS", "e_p (m)", "e_h (m)", "NIS (maneuvers)", "e_h (maneuvers)", "e_p^m (m)"], body),
        "",
        "**Paper (Sec. 6.1.3):** with Student-t (ν = 3) noise or random hard braking, CTC-KFF keeps e_h at "
        "2.6–2.8 m and NIS at 0.96–0.98.",
        "",
        f"**Ours:** across those stressed CTC-KFF settings, e_h {f(min(eh))}–{f(max(eh))} m and NIS "
        f"{f(min(nis), 2)}–{f(max(nis), 2)}.",
    ]


# --------------------------------------------------------------------------- Table 3

# (block, label, variant, reference variant for PET, paper CR %, CS m, PET s)
TABLE3 = (
    ("Default", "No V2V", "no_v2v", "no_v2v", 26.5, 5.4, 1.10),
    ("", "V2V", "v2v", "no_v2v", 7.5, 9.8, 4.53),
    ("Driver", "Alerted (0.53 s)", "reaction_alerted", "no_v2v", 1.5, 13.1, 4.93),
    ("", "Slow (1.65 s)", "reaction_slow", "no_v2v", 9.5, 8.2, 4.25),
    ("", "Impaired", "impaired", "no_v2v", 14.0, 7.2, 3.78),
    ("", "20% ignored", "ignore_20", "no_v2v", 14.0, 8.7, 3.70),
    ("Policy", "Fixed braking", "braking_fixed", "no_v2v", 5.0, 18.6, 4.69),
    ("", "BSM age 1 s", "bsm_age_1000", "no_v2v", 7.0, 10.0, 4.56),
    ("V2V penetration", "25%", "pen_25", "no_v2v", 26.0, 5.7, 1.25),
    ("", "50%", "pen_50", "no_v2v", 22.0, 6.7, 2.11),
    ("", "75%", "pen_75", "no_v2v", 14.0, 8.3, 3.16),
    ("Channel", "Ideal", "channel_ideal", "no_v2v", 3.5, 10.7, 4.80),
    ("Car following", "Krauss, no V2V", "krauss_no_v2v", "krauss_no_v2v", 27.0, 5.4, 0.95),
    ("", "Krauss", "krauss", "krauss_no_v2v", 6.0, 10.5, 4.63),
    ("", "IDM, no V2V", "idm_no_v2v", "idm_no_v2v", 8.0, 8.8, 1.64),
    ("", "IDM", "idm", "idm_no_v2v", 9.0, 9.6, 4.06),
    ("Traffic", "None, no V2V", "traffic_none_no_v2v", "traffic_none_no_v2v", 27.5, 5.2, 0.61),
    ("", "None", "traffic_none", "traffic_none_no_v2v", 7.0, 9.6, 4.56),
    ("", "2×, no V2V", "traffic_2x_no_v2v", "traffic_2x_no_v2v", 26.5, 5.5, 1.44),
    ("", "2×", "traffic_2x", "traffic_2x_no_v2v", 4.5, 9.9, 4.74),
    ("Jamming", "50% loss", "jam_50", "no_v2v", 10.0, 8.8, 4.36),
    ("", "100% loss", "jam_100", "no_v2v", 27.5, 5.7, 1.48),
)


def report_table3(results: Path) -> list[str]:
    rows = load_runs(results)
    g = by(rows, "variant")
    body = []
    for block, label, variant, reference, cr, cs, pet in TABLE3:
        data, ref = g.get((variant,), []), g.get((reference,), [])
        body.append([block, label,
                     f"{f(mean(scenario_means(data, 'pair_collision')), 1, True)} ({cr:.1f}%)",
                     f"{f(mean(scenario_means(data, 'pair_min_distance')))} ({cs:.1f})",
                     f"{f(mean(scenario_pet(data, ref)), 2)} ({pet:.2f})"])
    return [
        "# Table 3: outcome sensitivity",
        "",
        f"20 mined conflict scenarios × {seed_count(rows)} runs. Cells are **ours (paper)**. "
        "CR: conflict-pair collision rate; CS: closest separation of the pair; PET: post-encroachment time, "
        "capped at 5 s, over the scenarios whose no-V2V paths cross. Means over scenario means.",
        "",
        *table(["Factor", "Setting", "CR", "CS (m)", "PET (s)"], body),
        "",
        "The channel for every V2V row except *Ideal* is the stochastic model in this release, not the ray-traced "
        "channel; jamming rows drop the right-of-way violator's BSMs at the given rate.",
    ]


# --------------------------------------------------------------------------- Figs. 11-12

PAPER_FIGS = [
    "**Paper (Sec. 6.2.2, 20 scenarios × 100 runs):** RECAST improves closest separation by 4.68 ± 0.75 m and "
    "PET by 3.78 ± 0.26 s over trace replay (PET over the 16 crossing scenarios); individual scenarios gain up to "
    "8.6 m and 4.35 s; conflict-pair collisions fall from 26.5% to 3.8%. RECAST's separation is a few meters below "
    "the TraCI baseline's, attributed to its lossier channel.",
]


def report_figs(results: Path) -> list[str]:
    load_runs(results)
    figures = results / "figures"
    for stale in figures.glob("fig1[12]_*.pdf"):
        stale.unlink()
    subprocess.run([sys.executable, str(REPO / "tools" / "plot_responsive_vs_replay.py"), str(results)],
                   check=True, stdout=subprocess.DEVNULL)
    pdfs = sorted(p.name for p in figures.glob("fig1[12]_*.pdf"))
    missing = {"fig11_separation.pdf", "fig12_improvement.pdf"} - set(pdfs)
    if missing:
        raise RuntimeError(f"tectonic did not produce {', '.join(sorted(missing))} in {figures}")
    return [
        "# Figs. 11-12: responsive evaluation vs. trace replay",
        "",
        "```",
        (figures / "summary.txt").read_text().rstrip(),
        "```",
        "",
        *PAPER_FIGS,
        "",
        f"Figure sources: `{figures.relative_to(REPO) if figures.is_relative_to(REPO) else figures}/` — `fig11_separation.tex` (Fig. 11), "
        "`fig12_improvement.tex` (Fig. 12), their `.dat` data, and `per_scenario.csv`. "
        + f"Compiled: {', '.join(pdfs)}.",
    ]


# --------------------------------------------------------------------------- Sec. 6.2.1


def network_area_km2() -> float:
    """Area of the urban network's bounding box (convBoundary of the SUMO net)."""
    with gzip.open(REPO / "scenarios" / "sumo" / "rit" / "osm.net.xml.gz", "rt") as fh:
        head = fh.read(4096)
    x0, y0, x1, y1 = (float(v) for v in re.search(r'convBoundary="([^"]+)"', head).group(1).split(","))
    return (x1 - x0) * (y1 - y0) / 1e6


def vehicle_counts(run_dir: Path) -> tuple[int, int]:
    ids: set[str] = set()
    active: Counter[str] = Counter()
    with (run_dir / "trajectories.csv").open(newline="") as fh:
        for r in csv.DictReader(fh):
            ids.add(r["vehicle_id"])
            active[r["time"]] += 1
    return len(ids), max(active.values(), default=0)


def report_nysdot(results: Path) -> list[str]:
    rows = load_runs(results)
    area = network_area_km2()
    per_arm: dict[str, dict[str, list[float]]] = defaultdict(lambda: defaultdict(list))
    for r in rows:
        vehicles, peak = vehicle_counts(results / r["result_dir"])
        arm = per_arm[r["variant"]]
        arm["vehicles"].append(vehicles)
        arm["peak"].append(peak)
        arm["density"].append(peak / area)
        arm["eb"].append(num(r["meta.emergency_brake_events"]) / vehicles)
        arm["eb_share"].append(num(r["meta.emergency_braking_vehicles"]) / vehicles)
        arm["hazard"].append(num(r["meta.hazard_onsets"]) / vehicles)
        arm["collisions"].append(num(r["meta.collisions"]))
        arm["alerts"].append(num(r["meta.alerts_issued"]))
    metrics = (("vehicles", "Vehicles in 10 min", 0), ("peak", "Peak active vehicles", 0),
               ("density", "Peak density (veh/km² of bounding box)", 1),
               ("eb", "Emergency-braking onsets per vehicle", 2), ("eb_share", "Share of vehicles that brake hard", 2),
               ("hazard", "TTC/TCA hazard onsets per vehicle", 2), ("collisions", "Collisions per run", 1),
               ("alerts", "V2V alerts issued per run", 0))
    arms = [a for a in ("no_v2v", "v2v") if a in per_arm]
    body = [[label, *(pm(*mean_ci(per_arm[a][key]), digits) for a in arms)] for key, label, digits in metrics]
    # Onsets are counted at the 1 ms step, so one vehicle whose deceleration flickers across the
    # threshold can add thousands; the median over seeds shows when a single run dominates the mean.
    body.insert(4, ["Emergency-braking onsets per vehicle (median over seeds)",
                    *(f(statistics.median(per_arm[a]["eb"]), 2) for a in arms)])
    eb = {a: statistics.median(per_arm[a]["eb"]) for a in arms}
    hz = {a: mean(per_arm[a]["hazard"]) for a in arms}
    return [
        "# Sec. 6.2.1: closed-loop safety benefit of V2V (urban network)",
        "",
        f"Rochester-area network ({area:.1f} km² bounding box), 10 simulated minutes, {seed_count(rows)} seeds "
        "(mean ± 95% CI over seeds). Emergency braking: deceleration above 80% of the vehicle's maximum. "
        "Hazard onsets: distinct episodes of same-lane TTC ≤ 4 s or crossing TCA ≤ 4 s with DCA ≤ 8 m.",
        "",
        *table(["Metric", *("No V2V" if a == "no_v2v" else "V2V" for a in arms)], body),
        "",
        "**Paper:** at 800 vehicles/km², no V2V gives about four TTC violations per vehicle in 10 minutes and V2V "
        "nearly eliminates them; V2V reduces emergency braking by an order of magnitude.",
        "",
        f"**Ours:** emergency-braking onsets per vehicle (median over seeds) go {f(eb['no_v2v'], 2)} → {f(eb['v2v'], 2)} "
        f"with V2V; hazard onsets go {f(hz['no_v2v'], 2)} → {f(hz['v2v'], 2)} per vehicle." if len(arms) == 2 else "",
    ]


# --------------------------------------------------------------------------- driver


@dataclass(frozen=True)
class Target:
    spec: str
    quick_seeds: int
    report: Callable[[Path], list[str]]
    in_all: bool = True   # included when no targets (or "all") are given


TARGETS = {
    "table2": Target("table2_ctckff_ablation", 2, report_table2),
    "stress": Target("ctckff_stress", 2, report_stress),
    "table3": Target("table3_sensitivity", 2, report_table3),
    "fig11-12": Target("fig11_12_responsive_vs_replay", 5, report_figs),
    "nysdot": Target("nysdot_urban", 1, report_nysdot, in_all=False),
}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    # Validated below rather than with `choices`: argparse in Python < 3.13 rejects a list default.
    parser.add_argument("targets", nargs="*", metavar="target", help=f"one or more of: {', '.join([*TARGETS, 'all'])} (default: all)")
    parser.add_argument("--quick", action="store_true", help="few seeds per target (a smoke check, not the paper's statistics)")
    parser.add_argument("--seeds", type=int, help="run only the first N seeds of each spec")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 1, help="parallel simulator runs")
    parser.add_argument("--out", type=Path, default=HERE / "out", help="results and reports (default: paper-results/out)")
    parser.add_argument("--report-only", action="store_true", help="only rebuild reports from existing results")
    args = parser.parse_args()
    args.targets = args.targets or ["all"]
    unknown = [t for t in args.targets if t not in TARGETS and t != "all"]
    if unknown:
        parser.error(f"unknown target(s): {', '.join(unknown)}; choose from {', '.join([*TARGETS, 'all'])}")
    explicit = [t for t in dict.fromkeys(args.targets) if t != "all"]
    names = list(dict.fromkeys([*(n for n, t in TARGETS.items() if t.in_all), *explicit])) if "all" in args.targets else explicit
    if "fig11-12" in names and not shutil.which("tectonic"):
        parser.error("the fig11-12 target needs tectonic on PATH to compile the figures "
                     "(https://tectonic-typesetting.github.io/; the Docker image includes it)")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if IN_DOCKER and not is_mounted(out):
        print(f"""
WARNING: {out} is not mounted from your machine, so every result will be deleted when this
container exits. To keep them, stop now (Ctrl-C) and run from the repository root instead:

    mkdir -p paper-results/out
    docker run --rm -v "$PWD/paper-results/out:{out}" recast python3 paper-results/reproduce.py ...
""", flush=True)

    failed = []
    for name in names:
        target = TARGETS[name]
        results = out / target.spec
        if not args.report_only:
            cmd = [sys.executable, str(REPO / "experiments" / "run_experiments.py"),
                   str(HERE / "specs" / f"{target.spec}.toml"), "--output", str(out), "--jobs", str(args.jobs)]
            seeds = args.seeds or (target.quick_seeds if args.quick else None)
            if seeds:
                cmd += ["--seeds", str(seeds)]
            print(f"== {name}: {' '.join(cmd)}", flush=True)
            if subprocess.run(cmd).returncode != 0:
                print(f"== {name}: some runs failed; reporting on the runs that completed", flush=True)
                failed.append(name)
        report = "\n".join(target.report(results)) + "\n"
        (out / f"{name}.md").write_text(report)
        print(f"\n{report}\n{outputs_message(name, target, out)}", flush=True)
    if len(names) > 1:
        print("== All targets finished. Reports:\n" + "".join(f"   {shown(out / f'{n}.md')}\n" for n in names)
              + where_note(out), flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
