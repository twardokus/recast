#!/usr/bin/env bash
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set -euo pipefail

APP="${APP:-build-release/app}"
MINED_ROOT="${MINED_ROOT:-results/intersection-conflict-search}"
BEST_CANDIDATE="${BEST_CANDIDATE:-$MINED_ROOT/best_candidate.json}"
RESULTS_ROOT="${RESULTS_ROOT:-results/responsiveness-safety-mined}"
DURATION_MS="${DURATION_MS:-10000}"
SEED="${SEED:-12345}"
DELAY_MIN_MS="${DELAY_MIN_MS:-50}"
DELAY_MAX_MS="${DELAY_MAX_MS:-500}"
TRAJECTORY_LOG_INTERVAL_MS="${TRAJECTORY_LOG_INTERVAL_MS:-50}"
ATTACK_START_MS="${ATTACK_START_MS:-0}"
ATTACK_END_MS="${ATTACK_END_MS:-$DURATION_MS}"
ATTACK_DROP_RATE="${ATTACK_DROP_RATE:-1}"
ATTACK_TARGET_VEHICLE="${ATTACK_TARGET_VEHICLE:-1}"
UNSAFE_VEHICLE="${UNSAFE_VEHICLE:-1}"
FOCAL_VEHICLES="${FOCAL_VEHICLES:-0,1}"
VIS_START_S="${VIS_START_S:-0.6}"
VIS_END_S="${VIS_END_S:-10.0}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

if [[ ! -f "$BEST_CANDIDATE" ]]; then
  echo "error: best candidate file not found at $BEST_CANDIDATE" >&2
  echo "hint: run scripts/run_intersection_conflict_search.sh first, or set BEST_CANDIDATE=/path/to/best_candidate.json" >&2
  exit 1
fi

SUMOCFG="$(python3 -c 'import json, pathlib, sys; data=json.load(open(sys.argv[1])); print(pathlib.Path(data["trial"]["sumocfg"]))' "$BEST_CANDIDATE")"
if [[ ! -f "$SUMOCFG" ]]; then
  echo "error: mined SUMO config not found at $SUMOCFG" >&2
  exit 1
fi

run_case() {
  local label="$1"
  local mode="$2"
  shift 2
  "$APP" \
    -t "$DURATION_MS" \
    --sumo \
    -p "$SUMOCFG" \
    --seed "$SEED" \
    --framework-mode "$mode" \
    --delay-min "$DELAY_MIN_MS" \
    --delay-max "$DELAY_MAX_MS" \
    --trajectory-log-interval "$TRAJECTORY_LOG_INTERVAL_MS" \
    --unsafe-vehicle "$UNSAFE_VEHICLE" \
    --run-name "$label" \
    --results-root "$RESULTS_ROOT" \
    "$@"
}

run_case mined-non-responsive-replay replay
run_case mined-recast-responsive repaired-shadow
run_case mined-recast-jammed repaired-shadow \
  --attack-mode jam-v2x \
  --attack-start "$ATTACK_START_MS" \
  --attack-end "$ATTACK_END_MS" \
  --attack-drop-rate "$ATTACK_DROP_RATE" \
  --attack-target-vehicle "$ATTACK_TARGET_VEHICLE" \
  --attack-seed "$((SEED + 4))"

replay_dir="$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name '*mined-non-responsive-replay*' -print | sort | tail -n 1)"
responsive_dir="$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name '*mined-recast-responsive*' -print | sort | tail -n 1)"
jammed_dir="$(find "$RESULTS_ROOT" -maxdepth 1 -type d -name '*mined-recast-jammed*' -print | sort | tail -n 1)"

if [[ -z "$replay_dir" || -z "$responsive_dir" || -z "$jammed_dir" ]]; then
  echo "error: could not locate generated run directories under $RESULTS_ROOT" >&2
  exit 1
fi

python3 tools/analyze_responsive_safety.py \
  --vehicle-ids "$FOCAL_VEHICLES" \
  --title "Framework Comparison: RECAST vs Non-responsive Replay" \
  --description "This comparison isolates the methodological claim: a non-responsive replay keeps the mined vehicle traces fixed and can only reconstruct alert availability after the fact, while RECAST lets the same V2V awareness alter behavior in the simulation loop." \
  --runs \
  "Mined non-responsive replay=$replay_dir" \
  "Mined RECAST responsive=$responsive_dir" \
  --output-dir "$RESULTS_ROOT/framework-comparison"

python3 tools/analyze_responsive_safety.py \
  --vehicle-ids "$FOCAL_VEHICLES" \
  --title "RECAST Scenario Comparison: Clean vs Jammed V2X" \
  --description "This comparison stays within RECAST and evaluates safety/security conditions: the clean responsive run receives safety-relevant V2X input, while the jammed run suppresses that input for the focal vehicle and shows how the safety outcome changes." \
  --runs \
  "Mined RECAST responsive=$responsive_dir" \
  "Mined jammed RECAST=$jammed_dir" \
  --output-dir "$RESULTS_ROOT/recast-scenario-comparison"

python3 tools/visualize_sumo_replay.py \
  --runs \
  "Mined non-responsive replay=$replay_dir" \
  "Mined RECAST responsive=$responsive_dir" \
  --vehicle-id "$ATTACK_TARGET_VEHICLE" \
  --lead-vehicle-id 0 \
  --start "$VIS_START_S" \
  --end "$VIS_END_S" \
  --output-dir "$RESULTS_ROOT/visualizations/framework-comparison"

python3 tools/visualize_sumo_replay.py \
  --runs \
  "Mined RECAST responsive=$responsive_dir" \
  "Mined jammed RECAST=$jammed_dir" \
  --vehicle-id "$ATTACK_TARGET_VEHICLE" \
  --lead-vehicle-id 0 \
  --start "$VIS_START_S" \
  --end "$VIS_END_S" \
  --output-dir "$RESULTS_ROOT/visualizations/recast-scenario-comparison"

cat <<EOF

Mined responsiveness safety comparison complete.
Best candidate: $BEST_CANDIDATE
SUMO config: $SUMOCFG
Results root: $RESULTS_ROOT
Non-responsive replay run: $replay_dir
RECAST responsive run: $responsive_dir
Jammed RECAST run: $jammed_dir

Framework comparison artifacts:
  $RESULTS_ROOT/framework-comparison/responsive_safety_summary.csv
  $RESULTS_ROOT/framework-comparison/responsive_safety_report.html
  $RESULTS_ROOT/visualizations/framework-comparison/responsiveness_replay.html
  $RESULTS_ROOT/visualizations/framework-comparison/responsiveness_timelapse.svg

RECAST scenario comparison artifacts:
  $RESULTS_ROOT/recast-scenario-comparison/responsive_safety_summary.csv
  $RESULTS_ROOT/recast-scenario-comparison/responsive_safety_report.html
  $RESULTS_ROOT/visualizations/recast-scenario-comparison/responsiveness_replay.html
  $RESULTS_ROOT/visualizations/recast-scenario-comparison/responsiveness_timelapse.svg
EOF
