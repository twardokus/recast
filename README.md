# RECAST

Source code for *RECAST: Responsive Digital Shadowing for Closed-Loop Evaluation of Connected Vehicle Safety and Security* (SenSys '27). This repository contains the C++ simulation core (vehicle manager, CTC-KFF state estimation, V2V application and IEEE 1609.2 security services, and the channel-model interface) with SUMO, deterministic, and uniD traffic backends. It can evaluate V2V message delivery with a stochastic channel model, a fixed time-indexed replay, or a spatial channel map precomputed with Sionna RT.

To reproduce the paper's tables and figures, see [paper-results/](paper-results/README.md).

### Available from the authors upon request

- **GPU ray-tracing extensions**: our Sionna RT extensions for C-V2X sidelink signals and relevance-bounded trimming (Sec. 5.2–5.3). The simulator accepts precomputed channel maps (`--channel-model spatial-replay`; see [sionna-testing/](sionna-testing/README.md)), and the experiments in this repository use the built-in stochastic channel.
- **Unity project**: the automated twinning pipeline and the desktop and WebGL builds (Sec. 5.1, Appendix C). [map_error/](map_error/README.md) contains the scripts of the map-error study, which need this project and a GPU.
- **Generated datasets**: the datasets described in Appendix D, which are not released publicly for privacy reasons.

### Not included

- **Commercial OBU and C-V2X sidelink implementations**: the Cohda OBU interfaces and our SDR-based sidelink code, which are derived from license-restricted material. The field results of Sec. 5.3 and the SPS resource-exhaustion attack of Sec. 6.2.4 depend on them.
- **Recorded vehicle data**: the lidar, GPS, and V2V message traces used in Sec. 6.1, which cannot be released because of licensing and privacy restrictions. The CTC-KFF properties evaluated on these data are also evaluated on simulated ground truth (Table 2 and the stress tests), which [paper-results/](paper-results/README.md) reproduces.

## Build

The easiest route is the Docker image, which pins every dependency (including the SUMO build used for the paper) and runs the test suite:

```bash
docker build -t recast .
docker run --rm -it recast        # shell in /recast, with build-release/app built
```

To build natively instead: requirements are a C++20 compiler, CMake ≥ 3.10, [SUMO](https://eclipse.dev/sumo/) built with libsumo, Eigen 3, OpenSSL, and Catch2 v3. The experiment scripts need Python ≥ 3.11 (standard library only), and reproducing Figs. 11–12 needs [tectonic](https://tectonic-typesetting.github.io/). Tested on macOS with Apple clang 21, SUMO 1.28, Eigen 5.0, OpenSSL 4.0, and Catch2 3.16.

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release
cmake --build build-release --target app
```

SUMO is located automatically (`SUMO_ROOT`, `SUMO_HOME`, the `sumo` on `PATH`, Homebrew, or `~/sumo`); pass `-DSUMO_ROOT=/path/to/sumo` if that fails. Use a Release build for experiments; Debug is roughly 3-4x slower.

## Run

Runs are configured by a `key = value` file (see `./build-release/app -h` for the keys); experiment parameters are command-line flags, and `-t`/`--seed` override the configured duration and seed.

Deterministic smoke run:

```bash
./build-release/app --path experiments/configs/deterministic.conf --results-root results --run-name deterministic-smoke
```

SUMO run:

```bash
./build-release/app --path experiments/configs/fixture_sumo.conf -t 5000 --results-root results --run-name sumo-smoke
```

For batches (seeds, sweeps, ablation arms, confidence intervals), use the experiment runner described in [experiments/README.md](experiments/README.md).

### Seeds and randomness

`--seed` seeds every stochastic component, including SUMO itself (passed as SUMO's `--seed`, reduced modulo 2^31-1 and recorded as `sumo_seed` in `metadata.csv`). Without `--seed`, SUMO uses its built-in default seed. Different seeds only produce different SUMO traffic if the scenario has randomness, e.g. vehicle types with `speedDev` or `sigma` > 0 or randomized departures; a fully deterministic `.rou.xml` gives the same traffic for every seed.

`--pen-rate` sets the fraction of vehicles equipped with V2X. Each vehicle's equipment is drawn independently from the seed. Dropping position measurements is controlled separately with `--measurement-drop-rate`.

The main output directory contains trajectory, estimator, neighbor, and channel logs. `channel_events.csv` records the model used for each link evaluation plus distance, path gain, RSS, SINR, packet success probability, and delivery state when those values are available.

## Channel Models

Use `--channel-model` to select the channel behavior:

- `stochastic`: built-in stochastic path-loss and fading model.
- `replay`: time-indexed replay from `--channel-replay-csv`; useful for reproducing a fixed trajectory.
- `spatial-replay`: position-indexed lookup from `--channel-map-csv`; intended for closed-loop SUMO runs where vehicles can react and diverge from a precomputed trajectory.

Example spatial replay run with one of the small example maps in [sionna-testing/](sionna-testing/README.md):

```bash
./build-release/app \
  --path experiments/configs/deterministic.conf \
  --channel-model spatial-replay \
  --channel-map-csv sionna-testing/deterministic_spatial_smoke_channel_map.csv \
  --results-root results \
  --run-name deterministic-spatial
```

## Sionna Workflow

The recommended Sionna integration is a precomputed spatial channel map:

1. Build or choose a scene that matches the SUMO network geometry.
2. Generate a channel map by sampling road points and evaluating directed V2V links with Sionna RT.
3. Run the C++ digital twin with `--channel-model spatial-replay`.
4. Compare the resulting `channel_events.csv` with trajectory and application-layer metrics.

The runtime lookup uses SUMO-local `sim_x/sim_y` coordinates, not latitude/longitude, so reactive SUMO behavior can change vehicle positions while still using the nearest precomputed channel cell.

`tools/generate_sionna_channel_map.py` builds such a map with stock Sionna RT (GPU recommended; not needed for anything in `paper-results/`).
