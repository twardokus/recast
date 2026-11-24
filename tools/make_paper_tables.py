#!/usr/bin/env python3
"""Paper-ready LaTeX tables and a numbers sheet from the revision experiments.

Reads aggregated results under results/experiments/ (run each spec with
experiments/run_experiments.py first) and writes, into the output directory:

  ctckff_ablation.tex     Sec. 6.1: arrival-time KF vs. compensated KF (no rollback) vs. CTC-KFF
  ctckff_stress.tex       Sec. 6.1: heavy-tailed noise and sudden-maneuver stress tests
  ctckff_cost.tex         Sec. 4/6.1: estimator cost and accuracy vs. history depth
  sensitivity.tex         Sec. 6.2: sensitivity of the V2V safety benefit over the mined conflict set
  jamming.tex             Sec. 6.3: jamming dose-response
  numbers.md              every headline number, with the experiment it comes from

All safety metrics are means over scenario means (each scenario averaged over its seeds),
with 95% Student-t intervals over scenarios. CTC-KFF metrics are means over seeds.

Usage:
    python3 tools/make_paper_tables.py [--results results/experiments] [--out DIR]
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "experiments"))
from run_experiments import T95, read_csv  # noqa: E402

PET_CAP_S = 5.0


def num(value: object) -> float:
    try:
        out = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return math.nan
    return out


def history(r: dict[str, str]) -> float:
    """Reconstructed-history p90 error; a filter without rollback never revises, so it equals pos_error_p90."""
    value = num(r.get("history_pos_error_p90"))
    return value if math.isfinite(value) else num(r.get("pos_error_p90"))


def mean(values) -> float:
    values = [v for v in values if math.isfinite(v)]
    return statistics.fmean(values) if values else math.nan


def mean_ci(values) -> tuple[float, float]:
    values = [v for v in values if math.isfinite(v)]
    if len(values) < 2:
        return (values[0] if values else math.nan), math.nan
    return statistics.fmean(values), T95.get(len(values) - 1, 1.96) * statistics.stdev(values) / math.sqrt(len(values))


def load(results: Path, name: str) -> list[dict[str, str]]:
    path = results / name / "runs.csv"
    if not path.exists():
        raise SystemExit(f"missing {path}; run experiments/specs/{name}.toml first")
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def group(rows, *keys):
    out = defaultdict(list)
    for r in rows:
        out[tuple(r[k] for k in keys)].append(r)
    return out


def fmt(value: float, digits: int = 1, pct: bool = False) -> str:
    if not math.isfinite(value):
        return "--"
    return f"{value * 100:.{digits}f}\\%" if pct else f"{value:.{digits}f}"


def pm(m: float, ci: float, digits: int = 1, pct: bool = False) -> str:
    if not math.isfinite(ci):
        return fmt(m, digits, pct)
    scale = 100 if pct else 1
    tail = "\\%" if pct else ""
    return f"{m * scale:.{digits}f}{tail}\\,$\\pm$\\,{ci * scale:.{digits}f}"


# --------------------------------------------------------------------------- CTC-KFF


METHODS = (("arrival_time_kf", "Arrival-time KF"),
           ("compensated_kf", "Compensated KF (no rollback)"),
           ("ctc_kff", "CTC-KFF (rollback + reprojection)"))


def ctckff_ablation(results: Path, out: Path, notes: list[str]) -> None:
    rows = load(results, "ctckff_reliability")
    g = group(rows, "variant", "param.delay-max", "param.measurement-drop-rate")
    short = {"arrival_time_kf": "Arrival", "compensated_kf": "Comp.", "ctc_kff": "CTC-KFF"}
    lines = [r"\begin{table}[t]", r"\centering\small",
             r"\caption{CTC-KFF ablation under delayed and lost measurements.}",
             r"\label{tab:ctckff-ablation}",
             r"\begin{tabular}{@{}llccc@{}}", r"\toprule",
             "$d_{\\max}$ & Metric & " + " & ".join(short[k] for k, _ in METHODS) + r" \\", r"\midrule"]
    for i, delay in enumerate(("500", "3000", "10000")):
        for j, (metric, label, digits) in enumerate((("nis_within_chi2_95", "NIS", 2), ("pos_error_p90", "$e_p$", 1),
                                                    ("history", "$e_h$", 1), ("vel_error_p90", "$e_v$", 1))):
            value = history if metric == "history" else (lambda r, m=metric: num(r[m]))
            cells = [f"{mean(value(r) for r in g.get((k, delay, '0.1'), [])):.{digits}f}" for k, _ in METHODS]
            lead = f"{int(delay) / 1000:g}\\,s" if j == 0 else ""
            lines.append(f"{lead} & {label} & " + " & ".join(cells) + r" \\")
        if i < 2:
            lines.append(r"\addlinespace")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    (out / "ctckff_ablation.tex").write_text("\n".join(lines) + "\n")

    def at(key, delay, drop, metric):
        return mean(num(r[metric]) for r in g.get((key, delay, drop), []))

    notes += ["## CTC-KFF ablation (ctckff_reliability; fixture SUMO scenario, ground truth = simulated state)",
              f"- 10 s max delay, 10% loss, p90 position error: arrival-time KF {at('arrival_time_kf', '10000', '0.1', 'pos_error_p90'):.1f} m, "
              f"compensated KF {at('compensated_kf', '10000', '0.1', 'pos_error_p90'):.1f} m, CTC-KFF {at('ctc_kff', '10000', '0.1', 'pos_error_p90'):.1f} m",
              "- reconstructed-history p90 (e_h; equals e_p for filters that never revise): " + "; ".join(
                  f"{int(d) // 1000 if int(d) >= 1000 else int(d) / 1000:g} s: arrival {mean(history(r) for r in g.get(('arrival_time_kf', d, '0.1'), [])):.1f}, "
                  f"compensated {mean(history(r) for r in g.get(('compensated_kf', d, '0.1'), [])):.1f}, "
                  f"CTC-KFF {mean(history(r) for r in g.get(('ctc_kff', d, '0.1'), [])):.1f} m" for d in ("500", "3000", "10000")),
              f"- same, NIS within bound: {at('arrival_time_kf', '10000', '0.1', 'nis_within_chi2_95'):.2f} / "
              f"{at('compensated_kf', '10000', '0.1', 'nis_within_chi2_95'):.2f} / {at('ctc_kff', '10000', '0.1', 'nis_within_chi2_95'):.2f}",
              f"- loss sweep at 10 s (0/10/30/50%), CTC-KFF p90: " + ", ".join(
                  f"{at('ctc_kff', '10000', d, 'pos_error_p90'):.1f}" for d in ("0.0", "0.1", "0.3", "0.5")) +
              " m; compensated KF: " + ", ".join(
                  f"{at('compensated_kf', '10000', d, 'pos_error_p90'):.1f}" for d in ("0.0", "0.1", "0.3", "0.5")) + " m",
              "- Reading: NIS consistency alone does not separate rollback from a well-tuned compensated filter "
              "(both ~0.97-0.99). Rollback's advantage is modest in the real-time estimate and large in the "
              "reconstructed history, which is what CTC-KFF is for.", ""]


def ctckff_stress(results: Path, out: Path, notes: list[str]) -> None:
    rows = load(results, "ctckff_stress")
    g = group(rows, "variant", "param.measurement-noise-dof", "param.maneuver-rate")
    noise = (("0", "Gaussian"), ("5", r"Student-$t$, $\nu{=}5$"), ("3", r"Student-$t$, $\nu{=}3$"))
    short = {"arrival_time_kf": "Arrival", "compensated_kf": "Comp.", "ctc_kff": "CTC-KFF"}
    noise_short = {"0": "Gauss.", "5": "$t_5$", "3": "$t_3$"}
    lines = [r"\begin{table}[t]", r"\centering\small",
             r"\caption{CTC-KFF stress tests at 10\,s maximum delay and 10\% loss: Gaussian vs.\ Student-$t$ measurement "
             r"noise ($\nu{=}5, 3$; same variance), without and with random hard braking (2 per vehicle-minute, "
             r"6\,m/s$^2$ for 2\,s). $e_p^{m}$: $e_p$ inside maneuver windows (brake onset to 1\,s after release). "
             r"Methods and metrics as in Table~\ref{tab:ctckff-ablation}.}",
             r"\label{tab:ctckff-stress}", r"\setlength{\tabcolsep}{3.5pt}",
             r"\begin{tabular}{@{}llcccccc@{}}", r"\toprule",
             r"& & \multicolumn{3}{c}{No maneuvers} & \multicolumn{3}{c}{Maneuvers} \\",
             r"\cmidrule(lr){3-5}\cmidrule(l){6-8}",
             r"Method & Noise & NIS & $e_p$ & $e_h$ & NIS & $e_h$ & $e_p^{m}$ \\", r"\midrule"]
    for key, _ in METHODS:
        for i, (dof, _) in enumerate(noise):
            plain = g.get((key, dof, "0"), [])
            man = g.get((key, dof, "2"), [])
            cells = [f"{mean(num(r['nis_within_chi2_95']) for r in plain):.2f}",
                     f"{mean(num(r['pos_error_p90']) for r in plain):.1f}",
                     f"{mean(history(r) for r in plain):.1f}",
                     f"{mean(num(r['nis_within_chi2_95']) for r in man):.2f}",
                     f"{mean(history(r) for r in man):.1f}",
                     f"{mean(num(r['maneuver_pos_error_p90']) for r in man):.1f}"]
            lines.append(f"{short[key] if i == 0 else ''} & {noise_short[dof]} & " + " & ".join(cells) + r" \\")
        if key != METHODS[-1][0]:
            lines.append(r"\addlinespace")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    (out / "ctckff_stress.tex").write_text("\n".join(lines) + "\n")

    def at(key, dof, rate, metric):
        return mean(num(r[metric]) for r in g.get((key, dof, rate), []))

    notes += ["## CTC-KFF stress tests (ctckff_stress)",
              f"- CTC-KFF NIS within bound: Gaussian {at('ctc_kff', '0', '0', 'nis_within_chi2_95'):.3f}, "
              f"t(5) {at('ctc_kff', '5', '0', 'nis_within_chi2_95'):.3f}, t(3) {at('ctc_kff', '3', '0', 'nis_within_chi2_95'):.3f}; "
              f"p90 {at('ctc_kff', '0', '0', 'pos_error_p90'):.1f} / {at('ctc_kff', '5', '0', 'pos_error_p90'):.1f} / "
              f"{at('ctc_kff', '3', '0', 'pos_error_p90'):.1f} m",
              f"- CTC-KFF with maneuvers (Gaussian): overall p90 {at('ctc_kff', '0', '2', 'pos_error_p90'):.1f} m, "
              f"inside maneuver windows {at('ctc_kff', '0', '2', 'maneuver_pos_error_p90'):.1f} m, "
              f"NIS {at('ctc_kff', '0', '2', 'nis_within_chi2_95'):.3f} (window NIS {at('ctc_kff', '0', '2', 'maneuver_nis_within_chi2_95'):.3f})",
              ""]


def ctckff_cost(results: Path, out: Path, notes: list[str]) -> None:
    rows = load(results, "ctckff_cost")
    for r in rows:
        nis = results / "ctckff_cost" / r["result_dir"] / "nis_events.csv"
        applied = sum(1 for _ in read_csv(nis)) if nis.exists() else 0
        stale = num(r.get("meta.timeline_stale_measurements"))
        r["stale_fraction"] = str(stale / (stale + applied)) if math.isfinite(stale) and stale + applied > 0 else "nan"
    g = group(rows, "variant", "param.delay-max", "param.timeline-window")
    lines = [r"\begin{table}[t]", r"\centering\small",
             r"\caption{CTC-KFF cost and accuracy vs.\ history depth $\tau$ at 10\,s maximum delay. "
             r"CPU: estimator time per run ($\approx$4,300 vehicle-seconds); memory: peak history per vehicle; "
             r"stale: measurements older than $\tau$ (discarded); $e_p$, $e_h$ as in Table~\ref{tab:ctckff-ablation}.}",
             r"\label{tab:ctckff-cost}",
             r"\begin{tabular}{@{}rccccc@{}}", r"\toprule",
             r"$\tau$ (s) & CPU (s) & Memory (kB) & Stale & $e_p$ (m) & $e_h$ (m) \\", r"\midrule"]
    for window in ("1000", "3000", "6000", "11000", "20000"):
        runs = g.get(("ctc_kff", "10000", window), [])
        kib = mean(num(r["meta.timeline_peak_kib_per_vehicle"]) for r in runs)
        lines.append(f"{int(window) / 1000:g} & {mean(num(r['meta.estimator_cpu_s']) for r in runs):.1f} & "
                     f"{kib * 1.024:.1f} & {mean(num(r['stale_fraction']) for r in runs) * 100:.0f}\\% & "
                     f"{mean(num(r['pos_error_p90']) for r in runs):.1f} & {mean(history(r) for r in runs):.1f} \\\\")
    base = g.get(("arrival_time_kf", "10000", "11000"), [])
    lines += [r"\midrule",
              f"\\multicolumn{{6}}{{@{{}}l}}{{Arrival-time KF: CPU {mean(num(r['meta.estimator_cpu_s']) for r in base):.1f}\\,s, "
              f"$e_p$ {mean(num(r['pos_error_p90']) for r in base):.1f}\\,m}} \\\\",
              r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    (out / "ctckff_cost.tex").write_text("\n".join(lines) + "\n")

    def at(key, delay, window, metric):
        return mean(num(r[metric]) for r in g.get((key, delay, window), []))

    notes += ["## CTC-KFF cost (ctckff_cost)",
              "- estimator CPU per run, CTC-KFF vs arrival-time KF, by max delay (tau = delay + 1 s): " + "; ".join(
                  f"{int(d) // 1000} s: {at('ctc_kff', d, w, 'meta.estimator_cpu_s'):.2f} vs {at('arrival_time_kf', d, w, 'meta.estimator_cpu_s'):.2f}"
                  for d, w in (("1000", "3000"), ("3000", "3000"), ("10000", "11000"))),
              f"- peak history at tau = 11 s: {at('ctc_kff', '10000', '11000', 'meta.timeline_peak_kib_per_vehicle') * 1.024:.1f} kB per vehicle "
              f"({at('ctc_kff', '10000', '11000', 'meta.timeline_peak_entries'):.0f} entries x 256 B)",
              f"- tau = 1 s at 10 s delay: {at('ctc_kff', '10000', '1000', 'stale_fraction') * 100:.0f}% of measurements discarded as stale; "
              f"real-time p90 {at('ctc_kff', '10000', '1000', 'pos_error_p90'):.1f} vs {at('ctc_kff', '10000', '11000', 'pos_error_p90'):.1f} m, "
              f"but reconstructed-history p90 " + ", ".join(
                  f"{mean(history(r) for r in g.get(('ctc_kff', '10000', w), [])):.1f}" for w in ("1000", "3000", "6000", "11000", "20000")) +
              " m at tau = 1/3/6/11/20 s",
              "- CPU timings vary with machine load between batches (this batch: ~2.5-2.7 s per run for both; "
              "the earlier batch: 3.0-4.1 s); the comparison within a batch is what holds.",
              f"- peak RSS (whole process, SUMO included): {at('ctc_kff', '10000', '11000', 'meta.peak_rss_mb'):.0f} MB", ""]


# --------------------------------------------------------------------------- safety


def scenario_means(rows, metric: str, transform=None) -> list[float]:
    per = defaultdict(list)
    for r in rows:
        v = num(r.get(metric))
        if transform:
            v = transform(v)
        if math.isfinite(v):
            per[r["scenario"]].append(v)
    return [statistics.fmean(v) for v in per.values() if v]


def pet_value(v: float) -> float:
    # Responsive runs whose paths no longer cross count as "no conflict" (capped); merge scenarios
    # (no crossing in any arm) are dropped by scenario_pet below.
    return min(v, PET_CAP_S) if math.isfinite(v) else PET_CAP_S


def scenario_pet(rows, reference_rows) -> list[float]:
    crossing = {r["scenario"] for r in reference_rows if math.isfinite(num(r.get("pair_pet")))}
    return scenario_means([r for r in rows if r["scenario"] in crossing], "pair_pet", pet_value)


SAFETY_COLUMNS = (
    ("pair_collision", "Coll.", 1, True),
    ("pair_min_distance", "Sep.\\ (m)", 1, False),
    ("pair_pet", "PET (s)", 2, False),
    ("pair_critical_exposure_s", "Exp.\\ (s)", 2, False),
    ("v2v_delivery_ratio", "PDR", 2, False),
)


def safety_cells(rows, reference_rows) -> list[str]:
    cells = []
    for metric, _, digits, pct in SAFETY_COLUMNS:
        values = scenario_pet(rows, reference_rows) if metric == "pair_pet" else scenario_means(rows, metric)
        cells.append(fmt(mean(values), digits, pct))
    return cells


def sensitivity(results: Path, out: Path, notes: list[str]) -> None:
    drv = load(results, "sensitivity_driver_new")
    t3 = load(results, "table3_existing")
    cf = load(results, "sensitivity_car_following")
    dens = load(results, "traffic_density")
    by = lambda rows, key="variant": group(rows, key)  # noqa: E731
    drv_g, t3_g = by(drv), by(t3)
    ref = drv_g[("non_responsive",)]

    blocks: list[tuple[str, list[tuple[str, list]]]] = [
        ("Default", [("No V2V response", ref), ("V2V response (default)", drv_g[("baseline",)])]),
        ("Reaction time", [("Alerted driver (median 0.53 s)", drv_g[("reaction_alerted",)]),
                           ("Slow driver (median 1.65 s)", drv_g[("reaction_slow",)]),
                           ("Texting", drv_g[("texting",)]),
                           ("Impaired (drunk, drowsy, 60 y)", drv_g[("impaired",)])]),
        ("Warning compliance", [("10\\% ignored", drv_g[("ignore_10",)]), ("20\\% ignored", drv_g[("ignore_20",)])]),
        ("Braking policy", [("Fixed 9 m/s$^2$", drv_g[("braking_fixed",)]),
                            ("Min.\\ decel.\\ 2.5 m/s$^2$", drv_g[("comfort_2_5",)]),
                            ("Min.\\ decel.\\ 4.5 m/s$^2$", drv_g[("comfort_4_5",)])]),
        ("Warning DCA$^\\dagger$", [("20 m (instant reaction, 9 m/s$^2$)", t3_g[("baseline",)])] +
                                    [(f"{d} m", t3_g[(f"warn_{d}",)]) for d in (12, 16, 24)]),
        ("BSM max.\\ age", [("100 ms", drv_g[("bsm_age_100",)]), ("1000 ms", drv_g[("bsm_age_1000",)])]),
        ("V2X penetration", [(f"{p}\\%", drv_g[(f"pen_{p}",)]) for p in (25, 50, 75)]),
        ("Channel", [("Ideal (all BSMs delivered)", drv_g[("channel_ideal",)])]),
    ]
    cf_g = group(cf, "variant", "param.car-following-model")
    blocks.append(("Car following$^\\ddagger$", [(m, (cf_g[("non_responsive", m)], cf_g[("responsive", m)]))
                                     for m in ("Krauss", "IDM")]))
    dens_g = group(dens, "variant", "param.sumo-route-file")
    labels = {"routes.bg0.rou.xml": "0$\\times$", "routes.bg0.5.rou.xml": "0.5$\\times$", "routes.rou.xml": "1$\\times$",
              "routes.bg2.rou.xml": "2$\\times$"}
    blocks.append(("Background traffic$^\\ddagger$", [(f"{labels[f]} default density",
                                           (dens_g[("non_responsive", f)], dens_g[("bsm_stochastic", f)])) for f in labels]))

    header = " & ".join(h for _, h, _, _ in SAFETY_COLUMNS)
    lines = [r"\begin{table*}[t]", r"\centering\small",
             r"\caption{Sensitivity of the V2V safety benefit over 20 mined conflict scenarios (10 seeds each), "
             r"varying one factor at a time from the default. Coll.: pair collision rate; Sep.: closest separation; "
             r"PET: post-encroachment time (capped at 5\,s; crossing scenarios only); Exp.: time in the critical region "
             r"(TCA $\le$ 4\,s, DCA $\le$ 8\,m); PDR: network-wide BSM delivery ratio. Means over scenario means. "
             r"$^\dagger$Run with an instant reaction and fixed 9\,m/s$^2$ braking, as in the original "
             r"single-scenario analysis; compare with its own first row. "
             r"$^\ddagger$Entries are no response / response under that setting.}",
             r"\label{tab:sensitivity}",
             r"\begin{tabular}{@{}ll" + "c" * len(SAFETY_COLUMNS) + r"@{}}", r"\toprule",
             f"Factor & Setting & {header} \\\\", r"\midrule"]
    for b, (factor, rows) in enumerate(blocks):
        for i, (setting, data) in enumerate(rows):
            if isinstance(data, tuple):
                a, c = (safety_cells(x, x if x is data[0] else data[0]) for x in data)
                cells = [f"{u} / {v}" for u, v in zip(a, c)]
            else:
                cells = safety_cells(data, ref)
            lines.append(f"{factor if i == 0 else ''} & {setting} & " + " & ".join(cells) + r" \\")
        if b != len(blocks) - 1:
            lines.append(r"\addlinespace")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table*}"]
    (out / "sensitivity.tex").write_text("\n".join(lines) + "\n")

    def paired_reduction(nr_rows, resp_rows, metric):
        nr = per_scenario(nr_rows, metric)
        rs = per_scenario(resp_rows, metric)
        diffs = [rs[s] - nr[s] for s in rs if s in nr]
        base = mean(nr.values())
        m, ci = mean_ci(diffs)
        return m / base if base else math.nan, ci / base if base else math.nan

    eb = []
    for f, lab in labels.items():
        m, ci = paired_reduction(dens_g[("non_responsive", f)], dens_g[("bsm_stochastic", f)], "meta.emergency_brake_events")
        coll = mean(scenario_means(dens_g[("non_responsive", f)], "pair_collision")), mean(
            scenario_means(dens_g[("bsm_stochastic", f)], "pair_collision"))
        eb.append(f"{lab.replace('$\\times$', 'x')}: emergency braking {m * 100:+.0f}% (95% CI {(m - ci) * 100:+.0f}% to {(m + ci) * 100:+.0f}%), "
                  f"pair collisions {coll[0] * 100:.1f}% -> {coll[1] * 100:.1f}%")
    pen25 = drv_g[("pen_25",)]
    notes += ["## Safety sensitivity (sensitivity_driver_new, table3_existing, sensitivity_car_following, traffic_density)",
              f"- default: pair collisions {fmt(mean(scenario_means(ref, 'pair_collision')), 1, True)} -> "
              f"{fmt(mean(scenario_means(drv_g[('baseline',)], 'pair_collision')), 1, True)}; separation "
              f"{fmt(mean(scenario_means(ref, 'pair_min_distance')))} -> {fmt(mean(scenario_means(drv_g[('baseline',)], 'pair_min_distance')))} m",
              f"- weakest setting, 25% penetration: collisions {fmt(mean(scenario_means(pen25, 'pair_collision')), 1, True)}, "
              f"separation {fmt(mean(scenario_means(pen25, 'pair_min_distance')))} m",
              "- emergency-braking change with V2V response, by background traffic (replaces the 87.5% figure; "
              "paired by scenario and seed, relative to no response):",
              *[f"  - {line}" for line in eb],
              "- caution: emergency-brake counts depend on the simulation step (1 ms here); collisions and separation are more robust.",
              ""]


def sensitivity_compact(results: Path, out: Path, notes: list[str]) -> None:
    """Single-column sensitivity table for the paper (Sec. 6.2.3), with jamming rows."""
    drv = group(load(results, "sensitivity_driver_new"), "variant")
    cf = group(load(results, "sensitivity_car_following"), "variant", "param.car-following-model")
    dens = group(load(results, "traffic_density"), "variant", "param.sumo-route-file")
    jam = group(load(results, "jamming_params"), "variant")
    ref = drv[("non_responsive",)]
    columns = (("pair_collision", 1, True), ("pair_min_distance", 1, False), ("pair_pet", 2, False))

    def cells(rows, reference):
        out_cells = []
        for metric, digits, pct in columns:
            values = scenario_pet(rows, reference) if metric == "pair_pet" else scenario_means(rows, metric)
            out_cells.append(fmt(mean(values), digits, pct))
        return out_cells

    blocks = [
        ("Default", [("No V2V", ref, ref), ("V2V", drv[("baseline",)], ref)]),
        ("Driver", [("Alerted (0.53\\,s)", drv[("reaction_alerted",)], ref),
                    ("Slow (1.65\\,s)", drv[("reaction_slow",)], ref),
                    ("Impaired", drv[("impaired",)], ref),
                    ("20\\% ignored", drv[("ignore_20",)], ref)]),
        ("Policy", [("Fixed braking", drv[("braking_fixed",)], ref),
                          ("BSM age 1\\,s", drv[("bsm_age_1000",)], ref)]),
        ("Pen.", [(f"{p}\\%", drv[(f"pen_{p}",)], ref) for p in (25, 50, 75)]),
        ("Channel", [("Ideal", drv[("channel_ideal",)], ref)]),
        ("CF model", [(f"{m}, no V2V", cf[("non_responsive", m)], cf[("non_responsive", m)])
                           if i == 0 else (m, cf[("responsive", m)], cf[("non_responsive", m)])
                           for m in ("Krauss", "IDM") for i in (0, 1)]),
        ("Traffic", [(f"{lab}, no V2V", dens[("non_responsive", f)], dens[("non_responsive", f)])
                     if i == 0 else (lab, dens[("bsm_stochastic", f)], dens[("non_responsive", f)])
                     for f, lab in (("routes.bg0.rou.xml", "None"), ("routes.bg2.rou.xml", "2$\\times$"))
                     for i in (0, 1)]),
        ("Jamming", [(f"{p}\\% loss", jam[(f"jam_v1_p{p}",)], jam[("non_responsive",)]) for p in (50, 100)]),
    ]
    lines = [r"\begin{table}[t]", r"\centering\small", r"\setlength{\tabcolsep}{4pt}",
             r"\caption{Sensitivity of V2V safety outcomes (20 scenarios, 10 runs each).}",
             r"\label{tab:sensitivity}",
             r"\begin{tabular}{@{}llccc@{}}", r"\toprule",
             r"& Setting & Coll. & Sep.\ (m) & PET (s) \\", r"\midrule"]
    for b, (factor, rows) in enumerate(blocks):
        for i, (label, data, reference) in enumerate(rows):
            lines.append(f"{factor if i == 0 else ''} & {label} & " + " & ".join(cells(data, reference)) + r" \\")
        if b != len(blocks) - 1:
            lines.append(r"\addlinespace")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table}"]
    (out / "sensitivity_compact.tex").write_text("\n".join(lines) + "\n")


def per_scenario(rows, metric) -> dict[str, float]:
    per = defaultdict(list)
    for r in rows:
        v = num(r.get(metric))
        if math.isfinite(v):
            per[r["scenario"]].append(v)
    return {s: statistics.fmean(v) for s, v in per.items()}


def jamming(results: Path, out: Path, notes: list[str]) -> None:
    rows = load(results, "jamming_params")
    g = group(rows, "variant")
    ref = g[("non_responsive",)]
    arms = [("No V2V response", "non_responsive"), ("V2V response, no attack", "responsive")] + \
           [(f"Jam violator, {p}\\% loss", f"jam_v1_p{p}") for p in (25, 50, 75, 100)] + \
           [(f"Jam all, {p}\\% loss", f"jam_all_p{p}") for p in (50, 100)]
    extra = (("meta.emergency_brake_events", "EB events", 1), ("meta.collisions", "Network coll.", 2))
    header = " & ".join(h for _, h, _, _ in SAFETY_COLUMNS) + " & " + " & ".join(h for _, h, _ in extra)
    lines = [r"\begin{table*}[t]", r"\centering\small",
             r"\caption{Safety impact of sidelink jamming over 20 mined conflict scenarios (10 seeds each). "
             r"``Jam violator'' drops the given fraction of BSMs from the right-of-way violator; ``jam all'' drops "
             r"them network-wide. Columns as in Table~\ref{tab:sensitivity}; EB events: emergency-braking onsets per run; "
             r"network coll.: collisions per run among all vehicles.}",
             r"\label{tab:jamming}",
             r"\begin{tabular}{@{}l" + "c" * (len(SAFETY_COLUMNS) + len(extra)) + r"@{}}", r"\toprule",
             f"Arm & {header} \\\\", r"\midrule"]
    for label, key in arms:
        data = g.get((key,), [])
        if not data:
            continue
        cells = safety_cells(data, ref) + [fmt(mean(scenario_means(data, m)), d) for m, _, d in extra]
        lines.append(f"{label} & " + " & ".join(cells) + r" \\")
    lines += [r"\bottomrule", r"\end{tabular}", r"\end{table*}"]
    (out / "jamming.tex").write_text("\n".join(lines) + "\n")

    def m(key, metric):
        return mean(scenario_means(g[(key,)], metric))

    resp_eb, jam_eb = m("responsive", "meta.emergency_brake_events"), m("jam_v1_p100", "meta.emergency_brake_events")
    resp_c, jam_c = m("responsive", "meta.collisions"), m("jam_v1_p100", "meta.collisions")
    notes += ["## Jamming (jamming_params)",
              f"- full jamming of the violator vs. no attack: pair collisions {fmt(m('responsive', 'pair_collision'), 1, True)} -> "
              f"{fmt(m('jam_v1_p100', 'pair_collision'), 1, True)} (no response: {fmt(m('non_responsive', 'pair_collision'), 1, True)}); "
              f"separation {fmt(m('responsive', 'pair_min_distance'))} -> {fmt(m('jam_v1_p100', 'pair_min_distance'))} m",
              f"- emergency-braking events per run {resp_eb:.1f} -> {jam_eb:.1f} ({(jam_eb / resp_eb - 1) * 100:+.0f}%); "
              f"network collisions per run {resp_c:.2f} -> {jam_c:.2f}"
              + (f" ({(jam_c / resp_c - 1) * 100:+.0f}%)" if resp_c else ""),
              "- dose-response, pair collisions by violator loss 25/50/75/100%: " + ", ".join(
                  fmt(m(f"jam_v1_p{p}", "pair_collision"), 1, True) for p in (25, 50, 75, 100)),
              "- this is a BSM-loss model in the mined scenarios; it complements, and does not replace, the paper's "
              "city-scale resource-exhaustion result (+31% emergency braking, +9% collisions).",
              ""]


def responsive_vs_replay(results: Path, notes: list[str]) -> None:
    summary = results / "responsive_vs_replay" / "figures" / "summary.txt"
    if summary.exists():
        notes += ["## Responsive vs. trace replay, Sec. 6.2.2 (responsive_vs_replay, 20 scenarios x 100 seeds)",
                  "```", summary.read_text().rstrip(), "```", ""]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--results", type=Path, default=REPO / "results" / "experiments")
    parser.add_argument("--ctckff-results", type=Path, default=REPO / "results" / "ctckff-history",
                        help="results root for the CTC-KFF specs (run with history-log)")
    parser.add_argument("--out", type=Path, default=REPO / "docs" / "revision-report" / "paper-tables")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    notes = ["# Numbers for the revised paper", "",
             "Generated by tools/make_paper_tables.py; each section names the experiment spec it comes from.", ""]
    for step in (ctckff_ablation, ctckff_stress, ctckff_cost):
        step(args.ctckff_results, args.out, notes)
    for step in (sensitivity, sensitivity_compact, jamming):
        step(args.results, args.out, notes)
    responsive_vs_replay(args.results, notes)
    (args.out / "numbers.md").write_text("\n".join(notes).replace("\\%", "%") + "\n")
    print("\n".join(notes))
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
