#!/usr/bin/env bash
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set -euo pipefail

APP="${APP:-build-release/app}"
RESULTS_ROOT="${RESULTS_ROOT:-results/responsiveness-safety-large-scale}"
DURATION_MS="${DURATION_MS:-60000}"
SEEDS="${SEEDS:-12345 22345 32345}"
DELAY_MIN_MS="${DELAY_MIN_MS:-50}"
DELAY_MAX_MS="${DELAY_MAX_MS:-500}"
TRAJECTORY_LOG_INTERVAL_MS="${TRAJECTORY_LOG_INTERVAL_MS:-100}"
STATE_LOG_INTERVAL_MS="${STATE_LOG_INTERVAL_MS:-100}"
ATTACK_START_MS="${ATTACK_START_MS:-0}"
ATTACK_END_MS="${ATTACK_END_MS:-$DURATION_MS}"
ATTACK_DROP_RATE="${ATTACK_DROP_RATE:-1}"
ATTACK_TARGET_VEHICLE="${ATTACK_TARGET_VEHICLE:-all}"
LEAD_VEHICLE="${LEAD_VEHICLE:-9}"
SCENARIO_BRAKE_TIME_MS="${SCENARIO_BRAKE_TIME_MS:-20000}"
SCENARIO_BRAKE_SPEED="${SCENARIO_BRAKE_SPEED:-0}"
SCENARIO_BRAKE_DECEL="${SCENARIO_BRAKE_DECEL:-6}"
SOURCE_ARGS="${SOURCE_ARGS:-}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

if [[ -n "$SOURCE_ARGS" ]]; then
  read -r -a source_args <<< "$SOURCE_ARGS"
else
  source_args=(
    --sumo
    -p scenarios/sumo/rit/osm.sumocfg
    --scenario-brake-vehicle "$LEAD_VEHICLE"
    --scenario-brake-time "$SCENARIO_BRAKE_TIME_MS"
    --scenario-brake-speed "$SCENARIO_BRAKE_SPEED"
    --scenario-brake-decel "$SCENARIO_BRAKE_DECEL"
  )
fi

mkdir -p "$RESULTS_ROOT"

run_case() {
  local label="$1"
  local mode="$2"
  local seed="$3"
  shift 3
  "$APP" \
    -t "$DURATION_MS" \
    "${source_args[@]}" \
    --seed "$seed" \
    --framework-mode "$mode" \
    --delay-min "$DELAY_MIN_MS" \
    --delay-max "$DELAY_MAX_MS" \
    --trajectory-log-interval "$TRAJECTORY_LOG_INTERVAL_MS" \
    --state-log-interval "$STATE_LOG_INTERVAL_MS" \
    --run-name "$label-seed-$seed" \
    --results-root "$RESULTS_ROOT" \
    "$@"
}

replay_dirs=()
responsive_dirs=()
jammed_dirs=()

for seed in $SEEDS; do
  run_case large-replay replay "$seed"
  run_case large-recast-responsive repaired-shadow "$seed"
  run_case large-recast-jammed repaired-shadow "$seed" \
    --attack-mode jam-v2x \
    --attack-start "$ATTACK_START_MS" \
    --attack-end "$ATTACK_END_MS" \
    --attack-drop-rate "$ATTACK_DROP_RATE" \
    --attack-target-vehicle "$ATTACK_TARGET_VEHICLE" \
    --attack-seed "$((seed + 4))"

  replay_dirs+=("$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name "*large-replay-seed-$seed*" -print | sort | tail -n 1)")
  responsive_dirs+=("$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name "*large-recast-responsive-seed-$seed*" -print | sort | tail -n 1)")
  jammed_dirs+=("$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name "*large-recast-jammed-seed-$seed*" -print | sort | tail -n 1)")
done

join_by_comma() {
  local IFS=","
  echo "$*"
}

replay_joined="$(join_by_comma "${replay_dirs[@]}")"
responsive_joined="$(join_by_comma "${responsive_dirs[@]}")"
jammed_joined="$(join_by_comma "${jammed_dirs[@]}")"

python3 tools/analyze_large_scale_safety.py \
  --title "Large-Scale Framework Comparison: RECAST vs Non-responsive Replay" \
  --description "Longer Rochester SUMO runs across multiple seeds compare fixed non-responsive replay against RECAST responsive execution. The plots aggregate all logged vehicle-pair safety states instead of focusing on one mined conflict." \
  --groups \
  "Non-responsive replay=$replay_joined" \
  "RECAST responsive=$responsive_joined" \
  --output-dir "$RESULTS_ROOT/framework-comparison"

python3 tools/analyze_large_scale_safety.py \
  --title "Large-Scale RECAST Scenario Comparison: Clean vs Jammed V2X" \
  --description "Longer Rochester SUMO runs across multiple seeds compare clean RECAST against a V2X jamming scenario inside RECAST. The jammed condition drops safety-relevant V2X packets for the configured target set." \
  --groups \
  "RECAST responsive=$responsive_joined" \
  "Jammed RECAST=$jammed_joined" \
  --output-dir "$RESULTS_ROOT/recast-scenario-comparison"

cat <<EOF

Large-scale responsiveness safety evaluation complete.
Results root: $RESULTS_ROOT
Seeds: $SEEDS
Duration per run: $DURATION_MS ms

Framework comparison:
  $RESULTS_ROOT/framework-comparison/large_scale_safety_report.html
  $RESULTS_ROOT/framework-comparison/large_scale_group_summary.csv

RECAST scenario comparison:
  $RESULTS_ROOT/recast-scenario-comparison/large_scale_safety_report.html
  $RESULTS_ROOT/recast-scenario-comparison/large_scale_group_summary.csv
EOF
