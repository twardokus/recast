# Paper results

Scripts and experiment specs for reproducing, or approximating, the evaluation in *RECAST: Responsive Digital Shadowing for Closed-Loop Evaluation of Connected Vehicle Safety and Security* (SenSys '27) with the code in this repository.

| Target | Paper | Spec (`specs/`) | Runs | Time¹ |
|---|---|---|---|---|
| `table2` | Table 2, Sec. 6.1.3: CTC-KFF rollback ablation | `table2_ctckff_ablation.toml` | 45 | 1.5 min |
| `stress` | Sec. 6.1.3: heavy-tailed noise and hard-braking stress tests | `ctckff_stress.toml` | 90 | 3 min |
| `table3` | Table 3, Sec. 6.2.3: outcome sensitivity | `table3_sensitivity.toml` | 4,400 | 7 min |
| `fig11-12` | Figs. 11–12, Sec. 6.2.2: responsive vs. trace replay | `fig11_12_responsive_vs_replay.toml` | 6,000 | 19 min |

¹ Wall time on an 18-core Mac with all cores in use (about 30 minutes for all four targets). Each simulation is single-threaded; the runner spreads runs across cores.

## Quick start with Docker (recommended)

The image pins SUMO to the exact build used for the published numbers and compiles RECAST with its tests. Building it takes about 5–10 minutes; it needs Docker and about 1.3 GB of disk.

```bash
docker build -t recast .
mkdir -p paper-results/out
docker run --rm -v "$PWD/paper-results/out:/recast/paper-results/out" recast \
    python3 paper-results/reproduce.py --quick     # or drop --quick for the full runs, or name targets
```

Reports and results appear in `paper-results/out/` on the host. Results from the image agree with the paper statistically rather than digit for digit; see the [platform note](#platform-note). Give Docker as many CPUs as you can spare: the runs are spread across cores, so wall time scales with them.

## Quick start without Docker

1. Build the simulator (see the top-level [README](../README.md)) into `build-release/`, `build/` or `cmake-build-release/`, or point `CVDT_APP` at the `app` binary.
2. `fig11-12` also needs SUMO's Python tools for the TraCI baseline: set `SUMO_HOME` (the default is `~/sumo`).
3. Run, from the repository root:

```bash
python3 paper-results/reproduce.py --quick        # smoke check: a few seeds per target, about 8 minutes
python3 paper-results/reproduce.py                # all four targets at the paper's sample sizes
python3 paper-results/reproduce.py table2 stress  # selected targets
python3 paper-results/reproduce.py --report-only  # rebuild the reports from existing results
```

Results go to `paper-results/out/` (gitignored). Each target writes `out/<target>.md`, which shows our numbers beside the published ones, and keeps every run under `out/<spec name>/runs/` along with `runs.csv` (one row per run) and `summary.csv`. Completed runs are reused, so an interrupted batch can be resumed by running the same command again. `--quick` runs the first seeds of each spec, so a later full run builds on them. Use `--jobs N` to limit parallelism.

Python ≥ 3.11 with the standard library is enough for the scripts. The `fig11-12` target also requires [`tectonic`](https://tectonic-typesetting.github.io/) on `PATH` (the Docker image includes it); it compiles the figures from their pgfplots sources (`fig11_separation.tex`, `fig12_improvement.tex`), which are written with their `.dat` data to `out/fig11_12_responsive_vs_replay/figures/`.

Each spec can also be run directly with the general experiment runner, e.g. `python3 experiments/run_experiments.py paper-results/specs/table3_sensitivity.toml --output paper-results/out`; see [experiments/README.md](../experiments/README.md) for the spec format and the full list of metrics.

## What each target does

### Table 2: CTC-KFF ablation (`table2`)

The simulated scenario of Sec. 6.1.3: the fixture SUMO network for 120 s with 10 Hz position measurements (σ = 2 m). Measurement delays are drawn from U[0.05, d_max] s for d_max ∈ {0.5, 3, 10} s, with 10% loss. Three ways of handling a late measurement are compared:

- **Arrival-Time** (`arrival_time_kf`): apply the measurement when it arrives (`--standard-kf`).
- **No Rollback** (`compensated_kf`): re-reference the measurement to its observation time and inflate R for the delay, without revising the past (`--estimator-method compensated-kf`).
- **CTC-KFF** (`ctc_kff`): roll back to the observation time and re-project forward (`--timeline-kf`).

Reported: the fraction of NIS values within the χ²₀.₉₅ bound, and 90th-percentile errors for the current position (e_p), the reconstructed history (e_h, from `history_estimates.csv`) and velocity (e_v), all against SUMO ground truth.

### Stress tests (`stress`)

The 10 s / 10% loss setting of Table 2 with Student-t measurement noise (ν = 5 and 3, same 2 m standard deviation, while the filter still assumes Gaussian noise) and with random hard braking (6 m/s² for 2 s, twice per vehicle-minute), which the constant-velocity model does not anticipate. `e_p^m` restricts the error to maneuver windows.

### Table 3: sensitivity (`table3`)

The 20 mined conflict scenarios in `scenarios/mined/rit/` (vehicle 1 ignores right-of-way and V2V warnings), 10 runs each. One factor is varied at a time from the default: Wiedemann-99 car following, the human reaction-time model, braking at the required deceleration, 100% penetration, the stochastic channel, and background traffic as mined. All 22 rows live in one spec, so every row uses the same scenarios and seeds. Reported: conflict-pair collision rate (CR), closest separation (CS), and post-encroachment time (PET, capped at 5 s, over the scenarios whose unassisted paths cross).

### Figs. 11–12: responsive vs. trace replay (`fig11-12`)

The same 20 scenarios with 100 Monte Carlo runs each, under three arms:

- **Trace replay** (`non_responsive`): vehicles never react to V2V.
- **RECAST** (`recast`): drivers react to received BSMs.
- **TraCI** (`traci_disk`): the independent closed-loop SUMO/TraCI baseline in `scripts/traci_responsive_baseline.py`, with unit-disk reception and the same alert and braking rules.

The report has the headline gains (separation, PET, critical TCA, and collision rates) with 95% CIs. `tools/plot_responsive_vs_replay.py` writes Fig. 11 (closest separation per scenario for the three arms) and Fig. 12 (per-scenario gains of RECAST over trace replay).

## Differences from the paper's setup

- **Channel.** The RECAST arms here use the built-in stochastic channel, and they reproduce the published Table 3 and Figs. 11–12 exactly. The ray-traced C-V2X channel (not in this release) can be plugged in as a precomputed map with `--channel-model spatial-replay --channel-map-csv <map>`.
- **Jamming.** Table 3's jamming rows drop the right-of-way violator's BSMs at the given rate. The SPS resource-exhaustion attack of Sec. 6.2.4 and its city-scale scenario are not included.
- **Not covered here**: Fig. 10 (needs the recorded downtown dataset and the smoothing baselines), Fig. 5 (needs Sionna and the Unity scenes), and Figs. 7–9 and 15 (field hardware and GPU ray tracing).

## Expected results

Full-size runs of every target on this code, compared with the paper:

| Target | Outcome |
|---|---|
| Table 2 | **Exact match**: every cell (NIS, e_p, e_h, e_v for all three methods and delays). |
| Stress tests | **Match**: CTC-KFF e_h 2.6–2.8 m and NIS 0.96–0.98 under Student-t noise and hard braking, as stated in Sec. 6.1.3. |
| Table 3 | **Exact match**: all 22 rows (CR, CS, PET). |
| Figs. 11–12 | **Exact match**: separation gain 4.68 ± 0.75 m (max 8.60 m), PET gain 3.78 ± 0.26 s (max 4.35 s), pair collisions 26.5% → 3.8%. |

### Platform note

The simulator is deterministic for a given seed on a given platform. The exact matches above are from macOS (Apple clang, libc++) with the pinned SUMO build. On Linux, including the Docker image, the C++ standard library (libstdc++) turns the same random seed into different samples for `std::normal_distribution` and the other distributions used for measurement noise, reaction times and packet loss. Individual runs therefore differ, and the results agree statistically rather than digit for digit. Runs without random driver behavior (the no-V2V rows of Table 3) are identical across platforms.

Full-size results from the Docker image (Linux, GCC 13), with the paper in parentheses:

- **Table 2**: within rounding of the paper in most cells, and within about 1 m everywhere; e.g., at d_max = 10 s, e_h is 2.8 (2.7) m for CTC-KFF and e_p is 125.4 (126.4) m for arrival-time filtering.
- **Stress tests**: CTC-KFF e_h 2.6–2.8 m and NIS 0.96–0.98, as stated in the paper.
- **Table 3**: all no-V2V rows identical; closest separation within about 0.2 m and PET within about 0.2 s; collision rates within 1–7 collisions out of 200 runs per row (e.g., default V2V 5.0% (7.5%)), comparable to the seed-to-seed variation at 10 runs per scenario. Every conclusion of the table holds.

Other SUMO versions can also shift individual runs.

## Not part of the evaluation: Sec. 6.2.1

`specs/nysdot_urban.toml` (run with `python3 paper-results/reproduce.py nysdot`, about 4.5 minutes) approximates the urban study of Sec. 6.2.1 on the Rochester-area network in `scenarios/sumo/rit/` (about 4.8 × 3.2 km), 10 simulated minutes with and without V2V response over 5 seeds. The traffic demand used for the paper is not part of this release, and with the demand included here the study does **not** reproduce the published result, so it is excluded from the evaluated results and from `reproduce.py`'s default targets. Mean ± 95% CI over 5 seeds:

| Metric | No V2V | V2V |
|---|---|---|
| Emergency-braking onsets per vehicle (median over seeds) | 0.27 | 0.38 |
| Share of vehicles that brake hard | 0.14 ± 0.02 | 0.26 ± 0.03 |
| TTC/TCA hazard onsets per vehicle | 8.43 ± 0.39 | 8.92 ± 0.70 |
| Collisions per run | 21.8 ± 2.2 | 32.0 ± 3.6 |
| Peak density (veh/km²) | 6.4 | 8.6 |

The paper reports about 4 TTC violations per vehicle without V2V, nearly eliminated with V2V, and a tenfold drop in emergency braking at 800 vehicles/km². Note that onset counts use the 1 ms simulation step, so a single vehicle whose deceleration hovers at the threshold can add thousands of onsets to one run (seed 1 of the no-V2V arm); the report therefore also shows medians.
