#!/usr/bin/env bash
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set -euo pipefail

APP="${APP:-build-release/app}"
DURATION_MS="${DURATION_MS:-18000}"
SEED="${SEED:-12345}"
RESULTS_ROOT="${RESULTS_ROOT:-results/jamming-attack-responsiveness}"
DELAY_MIN_MS="${DELAY_MIN_MS:-50}"
DELAY_MAX_MS="${DELAY_MAX_MS:-500}"
ATTACK_START_MS="${ATTACK_START_MS:-9500}"
ATTACK_END_MS="${ATTACK_END_MS:-12500}"
ATTACK_DROP_RATE="${ATTACK_DROP_RATE:-1}"
ATTACK_TARGET_VEHICLE="${ATTACK_TARGET_VEHICLE:-20}"
LEAD_VEHICLE="${LEAD_VEHICLE:-9}"
VIS_START_S="${VIS_START_S:-8.0}"
VIS_END_S="${VIS_END_S:-16.8}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

if [[ -n "${SOURCE_ARGS:-}" ]]; then
  read -r -a source_args <<< "$SOURCE_ARGS"
else
  source_args=(
    --sumo
    -p scenarios/sumo/rit/osm.sumocfg
    --scenario-brake-vehicle "$LEAD_VEHICLE"
    --scenario-brake-time 9000
    --scenario-brake-speed 0
    --scenario-brake-decel 6
  )
fi

run_case() {
  local label="$1"
  shift
  "$APP" \
    -t "$DURATION_MS" \
    "${source_args[@]}" \
    --seed "$SEED" \
    --framework-mode repaired-shadow \
    --delay-min "$DELAY_MIN_MS" \
    --delay-max "$DELAY_MAX_MS" \
    --run-name "$label" \
    --results-root "$RESULTS_ROOT" \
    "$@"
}

run_case clean-responsive
run_case jammed-responsive \
  --attack-mode jam-v2x \
  --attack-start "$ATTACK_START_MS" \
  --attack-end "$ATTACK_END_MS" \
  --attack-drop-rate "$ATTACK_DROP_RATE" \
  --attack-target-vehicle "$ATTACK_TARGET_VEHICLE" \
  --attack-seed "$((SEED + 4))"

clean_dir="$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name '*clean-responsive*' -print | sort | tail -n 1)"
jammed_dir="$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name '*jammed-responsive*' -print | sort | tail -n 1)"

if [[ -z "$clean_dir" || -z "$jammed_dir" ]]; then
  echo "error: could not locate generated clean/jammed run directories under $RESULTS_ROOT" >&2
  exit 1
fi

python3 tools/visualize_sumo_replay.py \
  --runs "Clean responsive=$clean_dir" "Jammed responsive=$jammed_dir" \
  --vehicle-id "$ATTACK_TARGET_VEHICLE" \
  --lead-vehicle-id "$LEAD_VEHICLE" \
  --start "$VIS_START_S" \
  --end "$VIS_END_S" \
  --output-dir "$RESULTS_ROOT/visualizations"

cat <<EOF

Jamming attack comparison complete.
Results root: $RESULTS_ROOT
Clean responsive run: $clean_dir
Jammed responsive run: $jammed_dir

Artifacts:
  $RESULTS_ROOT/visualizations/responsiveness_timelapse.*
  $RESULTS_ROOT/visualizations/responsiveness_safety_traces.*
  $RESULTS_ROOT/visualizations/responsiveness_replay.html
EOF
