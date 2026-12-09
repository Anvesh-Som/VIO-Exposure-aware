#!/bin/bash
# same settings as runs/abc_q and runs/abc_e (corrected IMU noise, start 22), with per-point logs
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; S=/fs/gamma-projects/FFD3D/Junhui/vio_slides
for s in running-easy mocap-shake mocap-shake2; do for m in base ours; do
 d=$S/rec/$s-$m; mkdir -p $d
 ( [ $m = ours ] && export OV_BLAME=4,0 OV_EXPOSURE_NOISE=0.6,0.065
 OV_EXPOSURE_DEBUG_DIR=$d OV_EXPOSURE_DEBUG_EVERY=1000 OV_EXPOSURE_DEBUG_MAX=1 OV_EXPOSURE_CONTROL=baseline $W/build/v14/run_offline_msckf $W/configs/imutumvi/$s $W/data/raw/$s $d/state.txt 22 > $d/log 2>&1 ) &
done; done; wait
