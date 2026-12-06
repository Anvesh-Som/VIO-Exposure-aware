#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: bash run_openvins.sh /absolute/path/to/converted_output [--baseline]" >&2
  exit 2
fi
output=$(realpath "$1")
mode=${2:-exposure}
case "$mode" in
  exposure) csv="$output/exposure.csv"; label=exposure ;;
  --baseline) csv=""; label=baseline ;;
  *) echo "Unknown mode: $mode" >&2; exit 2 ;;
esac
if [[ "${ROS_DISTRO:-}" != galactic ]]; then
  echo "Source Galactic and your OpenVINS workspace inside Docker first." >&2
  exit 1
fi
for name in config/estimator_config.yaml exposure.csv bag/metadata.yaml; do
  [[ -f "$output/$name" ]] || { echo "Missing $output/$name" >&2; exit 1; }
done
csv_args=()
if [[ -n "$csv" ]]; then
  csv_args=(-p "exposure_csv:=$csv")
fi
# Uses the generated config directly, avoiding subscribe.launch.py's stereo defaults.
exec ros2 run ov_msckf run_subscribe_msckf --ros-args \
  -p "config_path:=$output/config/estimator_config.yaml" \
  "${csv_args[@]}" \
  -p serial_processing:=true \
  -p save_total_state:=true \
  -p verbosity:=DEBUG \
  -p "record_timing_filepath:=$output/timing_$label.csv" \
  -p "filepath_est:=$output/state_$label.txt" \
  -p "filepath_std:=$output/state_std_$label.txt" \
  -p "filepath_gt:=$output/state_gt_$label.txt"
