#!/usr/bin/env bash
# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set -euo pipefail

APP="${APP:-build-release/app}"
DURATION_MS="${DURATION_MS:-1000}"
SEED="${SEED:-12345}"
TOL="${TOL:-0.001}"
MAX_POS_ERROR="${MAX_POS_ERROR:-25}"

if [[ ! -x "$APP" ]]; then
  echo "error: app executable not found at $APP" >&2
  echo "hint: build with: cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release && cmake --build build-release --target app (or set APP=/path/to/app)" >&2
  exit 1
fi

run_once() {
  local measurement_noise="$1"
  local output
  output="$("$APP" -t "$DURATION_MS" --deterministic --seed "$SEED" --measurement-noise "$measurement_noise")"
  echo "$output" >&2
  echo "$output" | sed -n 's/^Results directory: "\(.*\)"$/\1/p' | tail -n 1
}

validate_run() {
  local dir="$1"
  local measurement_noise="$2"
  local max_pos_error="$3"
  local csv="$dir/kf_results.csv"
  local metadata="$dir/metadata.csv"

  [[ -f "$csv" ]] || { echo "error: missing $csv" >&2; exit 1; }
  [[ -f "$metadata" ]] || { echo "error: missing $metadata" >&2; exit 1; }

  grep -q "^seed,$SEED$" "$metadata" || {
    echo "error: metadata does not record seed $SEED" >&2
    exit 1
  }
  grep -q "^using_deterministic,1$" "$metadata" || {
    echo "error: metadata does not identify deterministic backend" >&2
    exit 1
  }
  grep -q "^measurement_noise_std,$measurement_noise$" "$metadata" || {
    echo "error: metadata does not record measurement noise $measurement_noise" >&2
    exit 1
  }

  awk -F, -v tol="$TOL" -v max_pos_error="$max_pos_error" '
    function abs(x) { return x < 0 ? -x : x }
    function fail(msg) { print "error: " msg > "/dev/stderr"; exit 1 }
    BEGIN { rows = 0 }
    /^#/ || NF == 0 || $1 == "time" { next }
    {
      rows++
      if ($1 != $1 || $3 != $3 || $4 != $4 || $7 != $7) {
        fail("NaN detected in CSV")
      }
      if ($7 + 0 > max_pos_error) {
        fail("position error exceeds " max_pos_error " m at t=" $1 " veh=" $2)
      }
      last_x[$2] = $3 + 0
      last_y[$2] = $4 + 0
      seen[$2] = 1
    }
    END {
      if (rows != 2002) {
        fail("expected 2002 vehicle rows, got " rows)
      }
      if (!seen[0] || !seen[1]) {
        fail("expected vehicles 0 and 1")
      }
      if (abs(last_x[0] - 10.0) > tol || abs(last_y[0] - 0.0) > tol) {
        fail("vehicle 0 final truth expected (10,0), got (" last_x[0] "," last_y[0] ")")
      }
      if (abs(last_x[1] - 100.0) > tol || abs(last_y[1] - -42.0) > tol) {
        fail("vehicle 1 final truth expected (100,-42), got (" last_x[1] "," last_y[1] ")")
      }
    }
  ' "$csv"
}

dir_a="$(run_once 2)"
dir_b="$(run_once 2)"

validate_run "$dir_a" 2 "$MAX_POS_ERROR"
validate_run "$dir_b" 2 "$MAX_POS_ERROR"

hash_a="$(shasum "$dir_a/kf_results.csv" | awk '{print $1}')"
hash_b="$(shasum "$dir_b/kf_results.csv" | awk '{print $1}')"

if [[ "$hash_a" != "$hash_b" ]]; then
  echo "error: seeded deterministic runs produced different CSV hashes" >&2
  echo "  $dir_a: $hash_a" >&2
  echo "  $dir_b: $hash_b" >&2
  exit 1
fi

zero_noise_dir="$(run_once 0)"
validate_run "$zero_noise_dir" 0 "$TOL"

awk -F, '
  function abs(x) { return x < 0 ? -x : x }
  function fail(msg) { print "error: " msg > "/dev/stderr"; exit 1 }
  /^#/ || NF == 0 || $1 == "time" { next }
  {
    if ($1 + 0 == 1.0 && $2 == 0 && abs(($5 + 0) - 10.0) > 0.001) {
      fail("zero-noise vehicle 0 final estimate expected x=10.0, got " $5)
    }
    if ($1 + 0 == 1.0 && $2 == 1 && abs(($6 + 0) - -42.0) > 0.001) {
      fail("zero-noise vehicle 1 final estimate expected y=-42.0, got " $6)
    }
  }
' "$zero_noise_dir/kf_results.csv"

echo "deterministic regression passed"
echo "  seed: $SEED"
echo "  noisy runs: $dir_a, $dir_b"
echo "  zero-noise run: $zero_noise_dir"
echo "  hash: $hash_a"
