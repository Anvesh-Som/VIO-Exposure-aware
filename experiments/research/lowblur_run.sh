#!/bin/bash
# [MODE=...] lowblur_run.sh <build> <sequence> <start> <name> [config set]: baseline run with gate dump and observation CSV -> runs/lowblur/<name>*
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; o=$W/runs/lowblur/$4; mkdir -p $o; c=$W/data/converted/$2; [ $5 ] && c=$W/configs/$5/$2
[ "$5" = stereocheck ] && { c=$W/configs/stereo400/$2; export OV_STEREO_CHECK=1; }
OV_GATE_DUMP=$o.gate OV_EXPOSURE_DEBUG_DIR=$o OV_EXPOSURE_DEBUG_EVERY=100000 OV_EXPOSURE_CONTROL=${MODE:-baseline} $W/build/$1/run_offline_msckf $c $W/data/raw/$2 $o.txt $3 > $o.log 2>&1
