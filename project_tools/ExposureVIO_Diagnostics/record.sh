#!/usr/bin/env bash
# Diagnostic playback setup with state/log outputs isolated from benchmark runs.
set -euo pipefail
if [[ $# -ne 2 ]]; then
  echo 'Usage: bash record.sh /datasets/converted_sequence /datasets/new_trace_directory' >&2
  exit 2
fi
sequence_dir=$(realpath "$1")
trace_dir=$(realpath -m "$2")
if [[ -e "$trace_dir/observations.csv" || -e "$trace_dir/msckf_observations.csv" ]]; then
  echo "A recording already exists in $trace_dir. Choose a fresh directory." >&2
  exit 2
fi
for name in config/estimator_config.yaml exposure.csv bag/metadata.yaml; do
  [[ -f "$sequence_dir/$name" ]] || { echo "Missing $sequence_dir/$name" >&2; exit 1; }
done
[[ "${ROS_DISTRO:-}" == galactic ]] || { echo 'Source Galactic and your workspace first.' >&2; exit 1; }
mkdir -p "$trace_dir"
export OV_EXPOSURE_DEBUG_DIR="$trace_dir"
export OV_EXPOSURE_DEBUG_EVERY="${OV_EXPOSURE_DEBUG_EVERY:-10}"
export OV_EXPOSURE_DEBUG_MAX="${OV_EXPOSURE_DEBUG_MAX:-100}"
# Reproduce the known launcher arguments, with result files redirected into
# this diagnostic directory. These do not touch benchmark result files.
ros2 run ov_msckf run_subscribe_msckf --ros-args \
  -p "config_path:=$sequence_dir/config/estimator_config.yaml" \
  -p "exposure_csv:=$sequence_dir/exposure.csv" \
  -p serial_processing:=true \
  -p save_total_state:=true \
  -p verbosity:=DEBUG \
  -p "record_timing_filepath:=$trace_dir/timing.csv" \
  -p "filepath_est:=$trace_dir/state_exposure.txt" \
  -p "filepath_std:=$trace_dir/state_std_exposure.txt" \
  -p "filepath_gt:=$trace_dir/state_gt_exposure.txt" \
  2>&1 | tee "$trace_dir/diagnostic.log"
