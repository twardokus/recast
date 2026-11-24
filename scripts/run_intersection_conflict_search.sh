#!/usr/bin/env bash
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set -euo pipefail

APP="${APP:-build-release/app}"
NET="${NET:-scenarios/sumo/rit/osm.net.xml.gz}"
RESULTS_ROOT="${RESULTS_ROOT:-results/intersection-conflict-search}"
DURATION_MS="${DURATION_MS:-10000}"
SEED="${SEED:-12345}"
MAX_MOVEMENT_PAIRS="${MAX_MOVEMENT_PAIRS:-8}"
OFFSETS="${OFFSETS:--0.6,-0.3,0,0.3,0.6}"
FINALISTS="${FINALISTS:-4}"
IGNORE_JUNCTION_PROB="${IGNORE_JUNCTION_PROB:-0.85}"
BACKGROUND_VEHICLES="${BACKGROUND_VEHICLES:-10}"
MIN_JUNCTION_DEGREE="${MIN_JUNCTION_DEGREE:-4}"
CONTEXT_RADIUS="${CONTEXT_RADIUS:-250}"
VISUAL_SCORE_WEIGHT="${VISUAL_SCORE_WEIGHT:-0.45}"
MAX_TURN_ANGLE="${MAX_TURN_ANGLE:-90}"
MIN_BACKGROUND_ROUTES="${MIN_BACKGROUND_ROUTES:-6}"
MIN_RESPONSIVE_IMPROVEMENT="${MIN_RESPONSIVE_IMPROVEMENT:-5}"
MIN_RESPONSIVE_DISTANCE="${MIN_RESPONSIVE_DISTANCE:-8}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

python3 scripts/mine_intersection_conflict.py \
  --app "$APP" \
  --net "$NET" \
  --results-root "$RESULTS_ROOT" \
  --duration-ms "$DURATION_MS" \
  --seed "$SEED" \
  --max-movement-pairs "$MAX_MOVEMENT_PAIRS" \
  --offsets="$OFFSETS" \
  --finalists "$FINALISTS" \
  --ignore-junction-prob "$IGNORE_JUNCTION_PROB" \
  --background-vehicles "$BACKGROUND_VEHICLES" \
  --min-junction-degree "$MIN_JUNCTION_DEGREE" \
  --context-radius "$CONTEXT_RADIUS" \
  --visual-score-weight "$VISUAL_SCORE_WEIGHT" \
  --max-turn-angle "$MAX_TURN_ANGLE" \
  --min-background-routes "$MIN_BACKGROUND_ROUTES" \
  --min-responsive-improvement "$MIN_RESPONSIVE_IMPROVEMENT" \
  --min-responsive-distance "$MIN_RESPONSIVE_DISTANCE"

cat <<EOF

Intersection conflict search complete.
Results root: $RESULTS_ROOT
Best candidate: $RESULTS_ROOT/best_candidate.json
Replay: $RESULTS_ROOT/visualizations/responsiveness_replay.html
Timelapse: $RESULTS_ROOT/visualizations/responsiveness_timelapse.*
Safety traces: $RESULTS_ROOT/visualizations/responsiveness_safety_traces.*
EOF
