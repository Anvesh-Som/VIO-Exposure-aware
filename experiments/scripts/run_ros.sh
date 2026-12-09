#!/bin/bash
# run inside the container: run_ros.sh <sequence> <orig_baseline|full|baseline|isotropic> <run dir> <playback rate>
# orig_baseline/full = original launcher (no CSV / full prototype); baseline/isotropic = control runner modes
source /opt/ros/galactic/setup.bash; source /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=$3/roslog
D=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/data/converted/$1
mkdir $3 || exit 1
csv=(-p exposure_csv:=$D/exposure.csv)
case $2 in orig_baseline) csv=() ;; full) ;; baseline|isotropic) export OV_EXPOSURE_CONTROL=$2 ;; *) exit 2 ;; esac
cp -r $D/config $3/config_snapshot; cp $D/exposure.csv $3/; echo $2 > $3/control_mode.txt; echo $D > $3/sequence_path.txt; echo $4 > $3/playback_rate.txt
$(ros2 pkg prefix ov_msckf)/lib/ov_msckf/run_subscribe_msckf --ros-args -p config_path:=$D/config/estimator_config.yaml "${csv[@]}" \
  -p serial_processing:=true -p save_total_state:=true -p verbosity:=DEBUG -p record_timing_filepath:=$3/timing.csv \
  -p filepath_est:=$3/state.txt -p filepath_std:=$3/state_std.txt -p filepath_gt:=$3/state_gt.txt > $3/run.log 2>&1 &
pid=$!
sleep 5
ros2 bag play $D/bag --rate $4 > $3/play.log 2>&1
sleep 30
kill -INT $pid; wait $pid
wc -l $3/state.txt
