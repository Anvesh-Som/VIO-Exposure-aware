#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 3 ]]; then
  echo 'Usage: bash run.sh /datasets/converted_sequence baseline|isotropic /datasets/fresh_run_directory' >&2
  exit 2
fi
sequence_dir=$(realpath "$1")
mode=$2
run_dir=$(realpath -m "$3")
case "$mode" in baseline|isotropic) ;; *) echo 'Choose baseline or isotropic.' >&2; exit 2 ;; esac
[[ "${ROS_DISTRO:-}" == galactic ]] || { echo 'Source Galactic and your workspace first.' >&2; exit 1; }
for name in config/estimator_config.yaml exposure.csv bag/metadata.yaml; do
  [[ -f "$sequence_dir/$name" ]] || { echo "Missing $sequence_dir/$name" >&2; exit 1; }
done
python3 - "$sequence_dir/config/estimator_config.yaml" <<'PY'
from pathlib import Path
import re,sys
text=Path(sys.argv[1]).read_text()
for name,accepted in [('max_cameras',{'1'}),('use_stereo',{'false','0'}),('use_klt',{'true','1'})]:
    match=re.search(r'^\s*'+name+r'\s*:\s*([^#\n]+)',text,re.M)
    if not match or match.group(1).strip().lower() not in accepted:
        sys.exit('This control targets the current monocular KLT setup. Check '+name+' in '+sys.argv[1])
PY
if [[ -e "$run_dir" ]]; then
  echo "Output directory already exists: $run_dir. Choose a fresh directory." >&2
  exit 2
fi
mkdir -p "$(dirname "$run_dir")"
mkdir "$run_dir"
cp -a "$sequence_dir/config" "$run_dir/config_snapshot"
cp "$sequence_dir/exposure.csv" "$run_dir/exposure.csv"
printf '%s\n' "$mode" > "$run_dir/control_mode.txt"
printf '%s\n' "$sequence_dir" > "$run_dir/sequence_path.txt"
export OV_EXPOSURE_CONTROL="$mode"
# Debug recording is excluded from this accuracy/throughput comparison.
unset OV_EXPOSURE_DEBUG_DIR OV_EXPOSURE_DEBUG_EVERY OV_EXPOSURE_DEBUG_MAX
echo "Control=$mode; exposure CSV loaded in both modes; debug recording disabled."
echo "Results: $run_dir"
echo "Start the same bag at --rate 1.0 in another sourced terminal."
ros2 run ov_msckf run_subscribe_msckf --ros-args \
  -p "config_path:=$sequence_dir/config/estimator_config.yaml" \
  -p "exposure_csv:=$sequence_dir/exposure.csv" \
  -p serial_processing:=true \
  -p save_total_state:=true \
  -p verbosity:=DEBUG \
  -p "record_timing_filepath:=$run_dir/timing.csv" \
  -p "filepath_est:=$run_dir/state.txt" \
  -p "filepath_std:=$run_dir/state_std.txt" \
  -p "filepath_gt:=$run_dir/state_gt.txt" \
  2>&1 | tee "$run_dir/run.log"
