#!/usr/bin/env bash
# Copyright 2026 Dhrgam AL Kafaf
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Milestone 8 evaluation, end to end: plays the three scenarios and the
# held-out step streams through the C++ monitor, scores them against the
# replay's ground truth and draws the ramp figures.
#
#   tools/run_evaluation.sh BIN_DIR OUT_DIR WORK_DIR
#
# BIN_DIR   folder with the built offline_runner and run_step_streams
#           (build/confidence_monitor after colcon build)
# OUT_DIR   gets evaluation/ and figures/ (results/ regenerates the
#           committed files)
# WORK_DIR  scratch folder for the monitor outputs (about 27 MB)
#
# Run from anywhere; paths inside the repository are found from this
# script's location. Takes about 20 seconds.

set -euo pipefail

if [[ $# -ne 3 ]]; then
  sed -n '20,28p' "$0" >&2
  exit 2
fi
bin=$1
out=$2
work=$3
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
config=$repo/src/confidence_monitor/config
replay=$repo/data/replay

mkdir -p "$work" "$out"
for scenario in noise_ramp fog_ramp clean_control; do
  "$bin/offline_runner" --params "$config/monitor.yaml" --thresholds "$config/baseline.yaml" \
    --scenario "$config/scenarios/$scenario.yaml" --replay-dir "$replay" \
    --output "$work/$scenario.csv"
done
"$bin/run_step_streams" --params "$config/monitor.yaml" \
  --calibration "$config/calibration.yaml" --evaluation "$config/evaluation.yaml" \
  --thresholds-dir "$repo/results/calibration/thresholds" --replay-dir "$replay" \
  --output "$work/step_streams.csv"
PYTHONDONTWRITEBYTECODE=1 python3 "$repo/tools/evaluate_monitor.py" \
  --params "$config/monitor.yaml" --calibration "$config/calibration.yaml" \
  --evaluation "$config/evaluation.yaml" --replay-dir "$replay" \
  --streams "$work/step_streams.csv" \
  --ramp "noise_ramp=$work/noise_ramp.csv" --ramp "fog_ramp=$work/fog_ramp.csv" \
  --ramp "clean_control=$work/clean_control.csv" \
  --out-dir "$out/evaluation"
PYTHONDONTWRITEBYTECODE=1 python3 "$repo/tools/plot_scenarios.py" \
  --frames-dir "$out/evaluation/ramp_frames" --baseline "$config/baseline.yaml" \
  --scenario noise_ramp --scenario fog_ramp --out-dir "$out/figures"
echo "run_evaluation: wrote $out/evaluation and $out/figures"
