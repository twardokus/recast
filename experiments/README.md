# Experiments

Every reported result should come from a spec in `specs/` run through `run_experiments.py`, so it can be regenerated with one command.

## Build

Use an optimized build for batches; a Debug build is roughly 3–4x slower.

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --target app
```

The runner finds `app` in `cmake-build-release/`, `build-release/`, `build/`, then any `cmake-build-*/`. Override with `app = "..."` in the spec or the `CVDT_APP` environment variable.

## Run

```bash
python3 experiments/run_experiments.py experiments/specs/smoke.toml            # all CPUs
python3 experiments/run_experiments.py experiments/specs/smoke.toml --jobs 4   # limit parallelism
python3 experiments/run_experiments.py experiments/specs/smoke.toml --dry-run  # print commands only
python3 experiments/run_experiments.py experiments/specs/smoke.toml --seeds 1   # only the first seed (quick check)
```

Completed runs are skipped when a batch is re-run, so an interrupted batch can be resumed; `--force` re-runs everything and `--aggregate-only` just rebuilds the CSVs.

Results go to `results/experiments/<name>/` (override with `--output`):

| File | Contents |
|---|---|
| `runs/<variant>/<sweep point>/seed_<n>/` | One run: simulator outputs plus `run.log` with the exact command |
| `runs.csv` | One row per run: sweep parameters and metrics |
| `summary.csv` | Per variant and sweep point: `mean`, `std`, and `ci95` (half-width of the 95% CI over seeds) for each metric |
| `spec.toml` | Copy of the spec that produced the results |

## Spec format

```toml
name = "example"                       # output directory name
config = "../configs/fixture_sumo.conf" # base config (scenario, duration, Unity); relative to this file
duration_ms = 600000                   # optional; overrides the config
seeds = { start = 1, count = 30 }      # or an explicit list: seeds = [1, 2, 3]

[base]                                 # flags for every run (CLI names without "--")
state-log-interval = 100
channel-log = "none"

[[variants]]                           # optional named arms, e.g. for ablations
name = "responsive"
flags = { reactive-v2x = true }

[[variants]]
name = "non_responsive"
flags = {}

[sweep]                                # cartesian product; each point runs once per seed
pen-rate = [0.25, 0.5, 1.0]
reactive-reaction-delay = [0, 500, 1000]
```

Boolean flags are passed only when `true`. Flags set in a variant override `[base]`, and sweep values override both.

### Scenario sets and pair metrics

Use `configs` instead of `config` to run every scenario in a set; each matching config becomes a `scenario` axis (labeled by its directory), and `summary_pooled.csv` pools over scenarios:

```toml
configs = "../../scenarios/mined/rit/*/scenario.conf"   # glob or list, relative to the spec
pair = [0, 1]                                           # also compute pair_* metrics for vehicles 0 and 1
```

In a scenario set each (scenario, seed index) runs with its own derived simulator seed (`app_seed` in `runs.csv`), so per-vehicle random draws such as driver reactions and V2X equipment are independent across scenarios; all arms share it, so comparisons stay paired.

`pair` adds `pair_min_distance` (closest separation while moving on crossing headings), `pair_critical_exposure_s`, `pair_critical_tca` (smallest TCA while in the critical region TCA <= 4 s, DCA <= 8 m, or 4 s if never in it), `pair_collision`, and predicted `pair_min_dca`/`pair_min_tca`.

### Comparing arms

```bash
python3 experiments/compare_arms.py results/experiments/mined_conflicts_rit --reference non_responsive
```

pairs every run with the reference arm on the same scenario and seed and reports, per arm and metric, the mean, the paired difference with a 95% CI over scenario means, and how many scenarios got safer or less safe (`comparison.csv`).

## Mined conflict scenarios

`scripts/mine_intersection_conflict.py` builds two-vehicle crossing conflicts (vehicle 1 ignores right-of-way and V2V warnings) with background traffic from a SUMO network, screens them with non-responsive runs, and exports the selected set with `--export-set`. The default `--selection screen` is outcome-blind: scenarios qualify by the severity of the unassisted conflict alone (minimum crossing distance at most 8 m), never by whether V2V helps. `--selection legacy` reproduces the original procedure, which kept only scenarios where the responsive run improved by a margin. The current set is in `scenarios/mined/rit/` (see its `manifest.csv`) and is evaluated by `specs/mined_conflicts_rit.toml`.

Background-density variants of each scenario (`routes.bg<scale>.rou.xml`, made by `scripts/scale_background_traffic.py`) keep the conflict pair and scale only the background vehicles; `specs/traffic_density.toml` selects them per run with `--sumo-route-file`, so densities stay paired by scenario and seed.

## Responsive TraCI baseline

`scripts/traci_responsive_baseline.py` is a closed-loop SUMO/TraCI coupling independent of RECAST. It uses a 0.1 s step, 10 Hz BSMs and unit-disk or ideal reception, with no SPS, 1609.2, ray tracing or estimator. Its drivers use RECAST's alert and braking rules: the same thresholds, the same reaction model and the same braking policy. It takes the app's command line and writes RECAST-format outputs, so a spec can run it as a variant with `app = "../../scripts/traci_responsive_baseline.py"`. A variant's `app` overrides the spec's, and it must exist exactly as given. `specs/traci_baseline.toml` pairs it with the RECAST arms on the mined RIT set.

Fidelity check: run both programs on C01–C08 with seed 11, a 1 ms step, an ideal channel and a fixed 1 s reaction time. They agree exactly on alerts, brakes, emergency-braking events and collisions in all but one scenario (C08: 13 vs 12 alerts, 10 vs 12 brakes). The pair minimum distance agrees within 0.2 m. With the default human reaction model, both draw from the same distribution, but each program uses its own generator, so individual runs differ.

## Metrics

`run_metrics()` in `run_experiments.py` computes per-run metrics; add new ones there as the simulator gains outputs. Current metrics:

- every numeric value in `metadata.csv`, prefixed `meta.` (e.g. `meta.safety_hazard_count`, `meta.min_ttc_s`, `meta.v2v_delivery_successes`)
- `v2v_delivery_ratio`
- safety outcomes from `metadata.csv`: `meta.emergency_brake_events`, `meta.collisions`, `meta.hazard_onsets` (TTC/TCA-DCA violation episodes), `meta.critical_exposure_s`, `meta.min_crossing_dca_m`, `meta.min_crossing_tca_s`, and the alert pipeline counters `meta.alerts_issued`, `meta.alerts_ignored`, `meta.alert_brakes`, `meta.alert_escalations`
- the same outcomes per vehicle-hour (`*_per_veh_hour`), which is comparable across arms with different traffic volumes
- `brake_commands`, `braking_vehicles` (from `control_events.csv`)
- `pos_rmse`, `pos_error_p50`, `pos_error_p90`, `vel_error_p50`, `vel_error_p90` (estimator error from `kf_results.csv`, at `state-log-interval`)
- `history_pos_error_p50/p90`: error of the reconstructed history (with `--timeline-kf --history-log`): the final estimate of each logged time once late measurements can no longer revise it, from `history_estimates.csv`. A filter that never revises its history has history error equal to `pos_error`.
- `nis_median`, `nis_within_chi2_95` (fraction of updates with NIS within the 95% chi-square bound), `update_pos_error_p50/p90` (from `nis_events.csv`, one row per applied measurement)
- `maneuver_pos_error_p50/p90`, `maneuver_nis_within_chi2_95`: the same, restricted to random-maneuver windows (`--maneuver-rate`; each window runs from the brake until 1 s after it ends)
- estimator cost from `metadata.csv`: `meta.estimator_cpu_s` (time in estimator ticks and measurement updates), `meta.timeline_replayed_updates` (measurements re-applied by replays), `meta.timeline_peak_entries` and `meta.timeline_peak_kib_per_vehicle` (largest history buffer), `meta.wall_clock_s`, `meta.peak_rss_mb` (whole process, SUMO included)

## Logging for large batches

Per-run output is dominated by the 1 ms estimator log and the per-link channel log. For batches, set `state-log-interval = 100` and `channel-log = "none"` in `[base]`: NIS is still recorded for every measurement in `nis_events.csv`, and delivery counts stay in `metadata.csv`. For a ~200-vehicle scenario this cuts output from about 900 MB to about 20 MB per simulated minute.
