#!/usr/bin/env bash
# Run okvis_trajectory on one dataset and keep everything needed to compare runs.
#
#   scripts/bench/run.sh <label> <config.yaml> <mav0 dir> [--deterministic]
#
# Writes ~/okvis-runs/<label>/{config.yaml,trajectory.csv,final_trajectory.csv,run.log,meta.txt}.
# OKVIS_BINARY overrides the binary (default: build/okvis_trajectory in this repo).
set -euo pipefail

if [[ $# -lt 3 ]]; then
  sed -n '2,8p' "$0"
  exit 2
fi

label=$1
config=$2
dataset=$3
deterministic=${4:-}

repo=$(cd "$(dirname "$0")/../.." && pwd)
binary=${OKVIS_BINARY:-$repo/build/okvis_trajectory}
out=${OKVIS_RUNS_DIR:-$HOME/okvis-runs}/$label

rm -rf "$out"
mkdir -p "$out"

if [[ "$deterministic" == "--deterministic" ]]; then
  # Insert the key as the first estimator parameter so it overrides the thread counts after them.
  awk '{ print } /^estimator_parameters:/ { print "    deterministic: true" }' "$config" > "$out/config.yaml"
elif [[ -n "$deterministic" ]]; then
  echo "unknown option: $deterministic" >&2
  exit 2
else
  cp "$config" "$out/config.yaml"
fi

{
  echo "label: $label"
  echo "binary: $binary"
  echo "binary_sha256: $(sha256sum "$binary" | cut -d' ' -f1)"
  echo "git: $(git -C "$repo" rev-parse HEAD)$(git -C "$repo" diff --quiet HEAD -- . ':!scripts' || echo '-dirty')"
  echo "config: $config"
  echo "dataset: $dataset"
  echo "deterministic: ${deterministic:+yes}"
  echo "started: $(date -u +%FT%TZ)"
} > "$out/meta.txt"

set +e
/usr/bin/time -v "$binary" \
  --config "$out/config.yaml" \
  --dataset "$dataset" \
  --trajectory "$out/trajectory.csv" \
  --final-trajectory "$out/final_trajectory.csv" \
  --vocabulary-dir "$repo/resources" \
  --progress-percent 0 \
  --timing > "$out/run.log" 2>&1
status=$?
set -e

echo "exit: $status" >> "$out/meta.txt"
echo "finished: $(date -u +%FT%TZ)" >> "$out/meta.txt"
for csv in trajectory.csv final_trajectory.csv; do
  if [[ -f "$out/$csv" ]]; then
    echo "$csv sha256: $(sha256sum "$out/$csv" | cut -d' ' -f1)" >> "$out/meta.txt"
  fi
done
grep -E 'Elapsed \(wall clock\)|Maximum resident set size' "$out/run.log" >> "$out/meta.txt" || true
echo "$out (exit $status)"
exit $status
