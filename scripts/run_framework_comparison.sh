#!/usr/bin/env bash
set -euo pipefail

APP="${APP:-build-release/app}"
DURATION_MS="${DURATION_MS:-5000}"
SEED="${SEED:-12345}"
RESULTS_ROOT="${RESULTS_ROOT:-results/framework-comparison}"
DELAY_MIN_MS="${DELAY_MIN_MS:-50}"
DELAY_MAX_MS="${DELAY_MAX_MS:-50}"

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

run_mode() {
  local mode="$1"
  "$APP" \
    -t "$DURATION_MS" \
    "${source_args[@]}" \
    --seed "$SEED" \
    --framework-mode "$mode" \
    --delay-min "$DELAY_MIN_MS" \
    --delay-max "$DELAY_MAX_MS" \
    --run-name "$mode" \
    --results-root "$RESULTS_ROOT"
}

run_mode replay
run_mode naive-shadow
run_mode repaired-shadow

if [[ "$RESULTS_ROOT" = /* ]]; then
  matlab_results_root="$RESULTS_ROOT"
else
  matlab_results_root="$PWD/$RESULTS_ROOT"
fi

cat <<EOF

Framework comparison complete.
Results root: $RESULTS_ROOT

MATLAB:
  resultsRoot = "$matlab_results_root";
  seedFilter = $SEED;
  experimentTag = "Framework comparison";
  maxRunsToPlot = [];
  run("$PWD/kalman-analysis/analyze_experiment_group.m")

Python visualization:
  python3 tools/visualize_sumo_replay.py --results-root "$RESULTS_ROOT" --modes replay,repaired-shadow
EOF
