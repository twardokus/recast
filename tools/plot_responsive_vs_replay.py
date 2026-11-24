#!/usr/bin/env python3
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

"""Figures and numbers for paper Sec. 6.2.2 (Figs. 11-12) from experiments/specs/responsive_vs_replay.toml.

Per scenario and arm, over the Monte Carlo seeds:
  TCA  pair_critical_tca: smallest time to closest approach while the pair is in the
       critical region (TCA <= 4 s, DCA <= 8 m); 4 s if it never enters it.
  DCA  pair_min_distance: closest actual separation of the pair (crossing headings).
       Predicted DCA (pair_min_dca) is also reported; it reaches ~0 m in nearly every run
       because a straight-line prediction passes through the other vehicle at some instant.
  PET  pair_pet: post-encroachment time at the crossing point, capped at 5 s (the SSAM
       conflict threshold). A run where the paths do not cross counts as 5 s when the
       trace-replay run with the same seed does cross (the responsive vehicle stopped
       short); scenarios whose replay paths never cross (merges) are left out of PET.

Predicted TCA/DCA understate the benefit of braking: a vehicle braking to a stop still
predicts a crossing conflict by straight-line extrapolation until it has stopped. Fig. 11
therefore plots closest separation and Fig. 12 plots PET and separation gains; the TCA
numbers are kept in per_scenario.csv and summary.txt.

Improvements are paired by seed (arm minus trace replay); per-scenario 95% CIs are
Student-t over seeds, and the headline mean has a 95% CI over the scenario means.
A scenario shows "no gain" when its mean improvement is below 0.5 m (separation) or
0.05 s (PET, TCA), or its CI includes zero.

Writes into <results>/figures/: per_scenario.csv, summary.txt, pgfplots data (*.dat),
and fig11_separation.tex / fig12_improvement.tex (standalone; compiled with tectonic if available).

Usage:
    python3 tools/plot_responsive_vs_replay.py results/experiments/responsive_vs_replay
"""

from __future__ import annotations

import argparse
import csv
import math
import shutil
import statistics
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experiments"))
from run_experiments import T95  # noqa: E402

REFERENCE = "non_responsive"
RESPONSIVE = "recast"
BASELINE = "traci_disk"
NO_GAIN_S = 0.05
PET_CAP_S = 5.0
NO_GAIN_M = 0.5


def t95(n: int) -> float:
    return T95.get(n - 1, 1.96) if n > 1 else math.nan


def mean_ci(values: list[float]) -> tuple[float, float]:
    values = [v for v in values if math.isfinite(v)]
    if not values:
        return math.nan, math.nan
    if len(values) == 1:
        return values[0], math.nan
    return statistics.fmean(values), t95(len(values)) * statistics.stdev(values) / math.sqrt(len(values))


def label(scenario: str) -> str:
    return f"C{int(scenario.lstrip('C'))}"


def load(results: Path) -> dict[tuple[str, str], dict[int, dict[str, float]]]:
    runs: dict[tuple[str, str], dict[int, dict[str, float]]] = defaultdict(dict)
    with (results / "runs.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            metrics = {}
            for key in ("pair_critical_tca", "pair_min_distance", "pair_min_dca", "pair_collision",
                        "pair_critical_exposure_s", "pair_pet"):
                try:
                    metrics[key] = float(row[key])
                except (KeyError, ValueError):
                    metrics[key] = math.nan
            runs[(row["scenario"], row["variant"])][int(row["seed"])] = metrics
    return runs


def pet_values(runs, scenario: str, arm: str) -> dict[int, float]:
    """PET per seed, capped; empty for a scenario whose replay paths never cross."""
    ref, other = runs.get((scenario, REFERENCE), {}), runs.get((scenario, arm), {})
    out = {}
    for seed in sorted(set(ref) & set(other)):
        if not math.isfinite(ref[seed]["pair_pet"]):
            continue
        value = other[seed]["pair_pet"]
        out[seed] = min(value if math.isfinite(value) else PET_CAP_S, PET_CAP_S)
    return out


def paired(runs, scenario: str, arm: str, key: str) -> list[float]:
    if key == "pair_pet":
        ref, other = pet_values(runs, scenario, REFERENCE), pet_values(runs, scenario, arm)
        return [other[s] - ref[s] for s in sorted(set(ref) & set(other))]
    ref, other = runs.get((scenario, REFERENCE), {}), runs.get((scenario, arm), {})
    return [other[s][key] - ref[s][key] for s in sorted(set(ref) & set(other))]


def write_dat(path: Path, header: list[str], rows: list[list[object]]) -> None:
    with path.open("w") as f:
        f.write(" ".join(header) + "\n")
        for row in rows:
            f.write(" ".join(f"{v:.4f}" if isinstance(v, float) else str(v) for v in row) + "\n")


FIG11 = r"""\documentclass[border=2pt]{standalone}
\usepackage{pgfplots}
\pgfplotsset{compat=1.18}
\begin{document}
\begin{tikzpicture}
\begin{axis}[width=12cm, height=4.6cm, ybar=0pt, bar width=3pt, ymin=0, ymax=YMAX, clip=false,
  ylabel={Closest separation (m)}, xlabel={Conflict scenario}, xtick=data,
  xticklabels from table={fig11_separation.dat}{label}, x tick label style={font=\scriptsize},
  y tick label style={font=\scriptsize}, label style={font=\small}, enlarge x limits=0.03,
  legend style={font=\scriptsize, at={(0.5,1.03)}, anchor=south, legend columns=-1, draw=none,
    /tikz/every even column/.append style={column sep=0.3cm}},
  legend image code/.code={\draw[#1] (0cm,-0.1cm) rectangle (0.2cm,0.12cm);}]
\addplot[fill=gray!55, draw=black, line width=0.2pt,
  error bars/.cd, y dir=both, y explicit, error bar style={line width=0.3pt}]
  table[x=idx, y=replay, y error=replay_ci] {fig11_separation.dat};
\addplot[fill=blue!55, draw=black, line width=0.2pt,
  error bars/.cd, y dir=both, y explicit, error bar style={line width=0.3pt}]
  table[x=idx, y=recast, y error=recast_ci] {fig11_separation.dat};
\addplot[fill=orange!70, draw=black, line width=0.2pt,
  error bars/.cd, y dir=both, y explicit, error bar style={line width=0.3pt}]
  table[x=idx, y=traci, y error=traci_ci] {fig11_separation.dat};
\legend{Trace replay (non-responsive), RECAST (responsive), TraCI (responsive)}
NOGAIN
\end{axis}
\end{tikzpicture}
\end{document}
"""

FIG12_PANEL = r"""\nextgroupplot[title={TITLE}, ylabel={YLABEL}, ymin=YMIN]
\draw[gray, dashed] (axis cs:0.4,0) -- (axis cs:1.6,0);
\addplot[only marks, mark=*, mark size=1.4pt, color=green!55!black,
  error bars/.cd, y dir=both, y explicit, error bar style={line width=0.3pt, green!55!black}]
  table[x=x, y=delta, y error=ci] {fig12_NAME_gain.dat};
\addplot[only marks, mark=*, mark size=1.4pt, color=red!75!black,
  error bars/.cd, y dir=both, y explicit, error bar style={line width=0.3pt, red!75!black}]
  table[x=x, y=delta, y error=ci] {fig12_NAME_nogain.dat};
\addplot[only marks, mark=-, mark size=14pt, line width=1.6pt, color=black] table[x=x, y=mean] {fig12_NAME_mean.dat};
"""

FIG12 = r"""\documentclass[border=2pt]{standalone}
\usepackage{pgfplots}
\pgfplotsset{compat=1.18}
\usepgfplotslibrary{groupplots}
\begin{document}
\begin{tikzpicture}
\begin{groupplot}[group style={group size=2 by 1, horizontal sep=1.6cm}, width=4.3cm, height=4.6cm,
  xmin=0.4, xmax=1.6, xtick=\empty, y tick label style={font=\scriptsize}, label style={font=\small},
  title style={font=\small}]
PANELS
\end{groupplot}
\end{tikzpicture}
\end{document}
"""


def main() -> int:
    global RESPONSIVE, BASELINE
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("results", type=Path)
    parser.add_argument("--responsive", default=RESPONSIVE, help="RECAST responsive arm")
    parser.add_argument("--baseline", default=BASELINE, help="TraCI baseline arm")
    args = parser.parse_args()
    RESPONSIVE, BASELINE = args.responsive, args.baseline
    runs = load(args.results)
    scenarios = sorted({s for s, _ in runs})
    out = args.results / "figures"
    out.mkdir(exist_ok=True)

    rows = []
    for scenario in scenarios:
        row: dict[str, object] = {"scenario": label(scenario)}
        for arm in (REFERENCE, RESPONSIVE, BASELINE):
            seeds = runs.get((scenario, arm), {})
            row[f"{arm}_seeds"] = len(seeds)
            for key, name in (("pair_min_distance", "min_dist"), ("pair_critical_tca", "tca"),
                              ("pair_min_dca", "pred_dca"), ("pair_collision", "collision"),
                              ("pair_critical_exposure_s", "exposure")):
                row[f"{arm}_{name}"], row[f"{arm}_{name}_ci"] = mean_ci([v[key] for v in seeds.values()])
            row[f"{arm}_pet"], row[f"{arm}_pet_ci"] = mean_ci(list(pet_values(runs, scenario, arm).values()))
        for arm in (RESPONSIVE, BASELINE):
            for key, name in (("pair_min_distance", "min_dist"), ("pair_critical_tca", "tca"), ("pair_pet", "pet")):
                row[f"{arm}_d{name}"], row[f"{arm}_d{name}_ci"] = mean_ci(paired(runs, scenario, arm, key))
        rows.append(row)

    def gained(row: dict, name: str, threshold: float) -> bool:
        m, ci = row[f"{RESPONSIVE}_d{name}"], row[f"{RESPONSIVE}_d{name}_ci"]
        return math.isfinite(m) and m >= threshold and m - (ci if math.isfinite(ci) else 0.0) > 0

    with (out / "per_scenario.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    # Fig. 11: closest separation per scenario.
    fig11 = [[i, r["scenario"], r[f"{REFERENCE}_min_dist"], r[f"{REFERENCE}_min_dist_ci"],
              r[f"{RESPONSIVE}_min_dist"], r[f"{RESPONSIVE}_min_dist_ci"],
              r[f"{BASELINE}_min_dist"], r[f"{BASELINE}_min_dist_ci"]] for i, r in enumerate(rows, 1)]
    write_dat(out / "fig11_separation.dat",
              ["idx", "label", "replay", "replay_ci", "recast", "recast_ci", "traci", "traci_ci"], fig11)
    top = max(r[f"{arm}_min_dist"] + (r[f"{arm}_min_dist_ci"] if math.isfinite(r[f"{arm}_min_dist_ci"]) else 0.0)
              for r in rows for arm in (REFERENCE, RESPONSIVE, BASELINE))
    marks = [rf"\node[font=\tiny, rotate=90, anchor=west] at (axis cs:{i},{top * 1.02:.2f}) {{no gain}};"
             for i, r in enumerate(rows, 1) if not gained(r, "min_dist", NO_GAIN_M)]
    ymax = top * (1.25 if marks else 1.05)
    (out / "fig11_separation.tex").write_text(FIG11.replace("NOGAIN", "\n".join(marks)).replace("YMAX", f"{ymax:.1f}"))

    # Fig. 12: per-scenario gains of RECAST over trace replay.
    panels = []
    # Panel order follows the paper: (a) closest separation, (b) PET.
    for name, title, ylabel, threshold in (("min_dist", "Closest separation", "Improvement (m)", NO_GAIN_M),
                                           ("pet", "PET", "Improvement (s)", NO_GAIN_S)):
        good, bad = [], []
        values = []
        for i, r in enumerate(rows, 1):
            m, ci = r[f"{RESPONSIVE}_d{name}"], r[f"{RESPONSIVE}_d{name}_ci"]
            if not math.isfinite(m):
                continue
            values.append(m)
            x = 1.0 + 0.35 * ((i * 0.618) % 1.0 - 0.5)
            (good if gained(r, name, threshold) else bad).append([x, m, ci if math.isfinite(ci) else 0.0])
        nan_row = [[math.nan, math.nan, math.nan]]
        write_dat(out / f"fig12_{name}_gain.dat", ["x", "delta", "ci"], good or nan_row)
        write_dat(out / f"fig12_{name}_nogain.dat", ["x", "delta", "ci"], bad or nan_row)
        write_dat(out / f"fig12_{name}_mean.dat", ["x", "mean"], [[1.0, statistics.fmean(values)]])
        low = min(m - ci for _, m, ci in good + bad)
        panels.append(FIG12_PANEL.replace("TITLE", title).replace("YLABEL", ylabel).replace("NAME", name)
                      .replace("YMIN", f"{min(0.0, low) * 1.1 - 0.2:.2f}"))
    (out / "fig12_improvement.tex").write_text(FIG12.replace("PANELS", "".join(panels)))
    # Single-panel versions for subfigures.
    for name, panel in zip(("separation", "pet"), panels):
        single = FIG12.replace("group size=2 by 1", "group size=1 by 1").replace("PANELS", panel)
        (out / f"fig12_{name}.tex").write_text(single)

    # Paper numbers.
    lines = []
    for arm, title in ((RESPONSIVE, "RECAST (responsive)"), (BASELINE, "TraCI baseline (responsive)")):
        lines.append(f"{title} vs. trace replay, {len(rows)} scenarios x {rows[0][f'{arm}_seeds']} seeds "
                     "(mean of scenario means, 95% CI over scenarios):")
        for name, unit, what in (("min_dist", "m", "closest separation gain"), ("pet", "s", "PET gain"),
                                 ("tca", "s", "critical-TCA gain")):
            vals = [r[f"{arm}_d{name}"] for r in rows if math.isfinite(r[f"{arm}_d{name}"])]
            m, ci = mean_ci(vals)
            best = max((r for r in rows if math.isfinite(r[f"{arm}_d{name}"])), key=lambda r: r[f"{arm}_d{name}"])
            lines.append(f"  {what:24s} {m:6.2f} {unit} +/- {ci:.2f}  (n={len(vals)}; largest {best[f'{arm}_d{name}']:.2f} {unit} in {best['scenario']})")
        for name, what, fmt in (("collision", "pair collisions", "{:.1%}"), ("min_dist", "closest separation", "{:.2f} m"),
                                ("pet", "PET", "{:.2f} s"), ("exposure", "critical exposure", "{:.2f} s")):
            ref = statistics.fmean(r[f"{REFERENCE}_{name}"] for r in rows if math.isfinite(r[f"{REFERENCE}_{name}"]))
            new = statistics.fmean(r[f"{arm}_{name}"] for r in rows if math.isfinite(r[f"{arm}_{name}"]))
            lines.append(f"  {what:24s} {fmt.format(ref)} -> {fmt.format(new)}")
        if arm == RESPONSIVE:
            for name, threshold, what in (("min_dist", NO_GAIN_M, "separation"), ("pet", NO_GAIN_S, "PET"),
                                          ("tca", NO_GAIN_S, "critical TCA")):
                misses = [r["scenario"] for r in rows if math.isfinite(r[f"{arm}_d{name}"]) and not gained(r, name, threshold)]
                lines.append(f"  no {what} gain: {len(misses)} scenario(s): {', '.join(misses) or 'none'}")
        lines.append("")
    merges = [r["scenario"] for r in rows if not math.isfinite(r[f"{RESPONSIVE}_dpet"])]
    lines.append(f"PET not defined (replay paths never cross): {', '.join(merges) or 'none'}")
    pred = mean_ci([r[f"{RESPONSIVE}_pred_dca"] - r[f"{REFERENCE}_pred_dca"] for r in rows])
    lines.append(f"Predicted min DCA (not plotted): replay {statistics.fmean(r[f'{REFERENCE}_pred_dca'] for r in rows):.2f} m, "
                 f"RECAST {statistics.fmean(r[f'{RESPONSIVE}_pred_dca'] for r in rows):.2f} m (diff {pred[0]:.2f} +/- {pred[1]:.2f})")
    (out / "summary.txt").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))

    if shutil.which("tectonic"):
        for tex in ("fig11_separation.tex", "fig12_improvement.tex", "fig12_pet.tex", "fig12_separation.tex"):
            result = subprocess.run(["tectonic", "--chatter", "minimal", tex], cwd=out, capture_output=True, text=True)
            if result.returncode != 0:
                print(f"tectonic failed on {tex}:\n{result.stderr[-2000:]}", file=sys.stderr)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
