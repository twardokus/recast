#!/usr/bin/env bash
set -euo pipefail

APP="${APP:-build-release/app}"
DURATION_MS="${DURATION_MS:-5000}"
SEED="${SEED:-12345}"
RESULTS_ROOT="${RESULTS_ROOT:-results/estimator-comparison}"
DELAY_MIN_MS="${DELAY_MIN_MS:-50}"
DELAY_MAX_MS="${DELAY_MAX_MS:-500}"
PARTICLE_COUNT="${PARTICLE_COUNT:-300}"
COMPARISONS="${COMPARISONS:-baseline-kf baseline-oosm baseline-particle ctc-kff}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

if [[ -n "${SOURCE_ARGS:-}" ]]; then
  read -r -a source_args <<< "$SOURCE_ARGS"
else
  source_args=(--deterministic)
fi

run_comparison() {
  local mode="$1"
  "$APP" \
    -t "$DURATION_MS" \
    "${source_args[@]}" \
    --seed "$SEED" \
    --framework-mode "$mode" \
    --particle-count "$PARTICLE_COUNT" \
    --delay-min "$DELAY_MIN_MS" \
    --delay-max "$DELAY_MAX_MS" \
    --run-name "$mode" \
    --results-root "$RESULTS_ROOT"
}

for comparison in $COMPARISONS; do
  run_comparison "$comparison"
done

if [[ "$RESULTS_ROOT" = /* ]]; then
  matlab_results_root="$RESULTS_ROOT"
else
  matlab_results_root="$PWD/$RESULTS_ROOT"
fi

cat <<EOF

Estimator baseline comparison complete.
Results root: $RESULTS_ROOT

MATLAB:
  resultsRoot = "$matlab_results_root";
  seedFilter = $SEED;
  experimentTag = "CTC-KFF vs estimator baselines";
  maxRunsToPlot = [];
  run("$PWD/kalman-analysis/analyze_experiment_group.m")
EOF
