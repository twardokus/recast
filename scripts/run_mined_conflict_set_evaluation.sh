#!/usr/bin/env bash
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set -euo pipefail

APP="${APP:-build-release/app}"
RESULTS_ROOT="${RESULTS_ROOT:-results/mined-conflict-set}"
DURATION_MS="${DURATION_MS:-10000}"
SEED="${SEED:-12345}"
MAX_MOVEMENT_PAIRS="${MAX_MOVEMENT_PAIRS:-14}"
OFFSETS="${OFFSETS:--0.8,-0.4,0,0.4,0.8}"
FINALISTS="${FINALISTS:-10}"
BACKGROUND_VEHICLES="${BACKGROUND_VEHICLES:-20}"
MIN_BACKGROUND_ROUTES="${MIN_BACKGROUND_ROUTES:-10}"
MIN_RESPONSIVE_IMPROVEMENT="${MIN_RESPONSIVE_IMPROVEMENT:-3}"
MIN_RESPONSIVE_DISTANCE="${MIN_RESPONSIVE_DISTANCE:-8}"
STATE_LOG_INTERVAL_MS="${STATE_LOG_INTERVAL_MS:-50}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

python3 scripts/mine_intersection_conflict.py \
  --app "$APP" \
  --results-root "$RESULTS_ROOT" \
  --duration-ms "$DURATION_MS" \
  --seed "$SEED" \
  --max-movement-pairs "$MAX_MOVEMENT_PAIRS" \
  --offsets="$OFFSETS" \
  --finalists "$FINALISTS" \
  --background-vehicles "$BACKGROUND_VEHICLES" \
  --min-background-routes "$MIN_BACKGROUND_ROUTES" \
  --min-responsive-improvement "$MIN_RESPONSIVE_IMPROVEMENT" \
  --min-responsive-distance "$MIN_RESPONSIVE_DISTANCE" \
  --state-log-interval "$STATE_LOG_INTERVAL_MS" \
  --keep-scenarios

python3 tools/analyze_mined_conflict_set.py \
  --candidates "$RESULTS_ROOT/evaluated_candidates.json" \
  --output-dir "$RESULTS_ROOT/aggregate-analysis"

cat <<EOF

Mined conflict set evaluation complete.
Results root: $RESULTS_ROOT
Accepted candidates: $RESULTS_ROOT/evaluated_candidates.json
Aggregate report: $RESULTS_ROOT/aggregate-analysis/mined_conflict_report.html
Aggregate summary: $RESULTS_ROOT/aggregate-analysis/mined_conflict_summary.csv
EOF
