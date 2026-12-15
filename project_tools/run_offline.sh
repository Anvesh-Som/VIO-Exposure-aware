#!/bin/bash
# Deterministic offline run without ROS playback; build it once inside the container (docs/PROJECT_GUIDE.md section 15).
# usage: run_offline.sh <converted dir> <raw dir with left_images/ and imu_data.txt> <mode> <state.txt> [first image]
# mode: baseline | isotropic | full | gyro | cross | gyroiso | coord | relink | hses | hsesiso. Optional: OV_BLAME="4,0" (soft gate), OV_EXPOSURE_NOISE="s0,a", OV_FAST_ACTIVE=<threshold>
H=$(cd "$(dirname "$0")/.." && pwd); B=$H/../build_offline
[ -x $B/run_offline_msckf ] || { cmake -S $H/ov_msckf -B $B -DENABLE_ROS=OFF -DCMAKE_BUILD_TYPE=Release && cmake --build $B --target run_offline_msckf -j 8; } || exit 1
OV_EXPOSURE_CONTROL=$3 $B/run_offline_msckf $1 $2 $4 $5
