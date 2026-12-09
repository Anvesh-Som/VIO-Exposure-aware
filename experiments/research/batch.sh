#!/bin/bash
# batch.sh <out dir name> <nproc>; stdin lines: <build> <mode[^gate|^weight][~nu,evidence][+s0,a][%FAST threshold after init][@config set, or @stereocheck = stereo400 with the left-right epipolar check]> <sequence> <first image>   (inside the container)
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; export W O=$W/runs/$1; mkdir -p $O
one() { b=$O/$1-$2-$3-$4; c=$W/data/converted/$3; m=${2%@*}; [[ $2 == *@* ]] && c=$W/configs/${2#*@}/$3
  [[ $m == *%* ]] && export OV_FAST_ACTIVE=${m#*%}; m=${m%\%*}
  [[ $m == *+* ]] && export OV_EXPOSURE_NOISE=${m#*+}
  m=${m%%+*}; [[ $m == *~* ]] && export OV_BLAME=${m#*~}; m=${m%~*}; [[ $m == *^* ]] && export OV_EXPOSURE_SPLIT=${m#*^}
  [[ $2 == *@stereocheck ]] && { c=$W/configs/stereo400/$3; export OV_STEREO_CHECK=1; }
  OV_EXPOSURE_CONTROL=${m%^*} $W/build/$1/run_offline_msckf $c $W/data/raw/$3 $b.txt $4 > $b.log 2>&1 || echo "FAILED $b"; }
export -f one; xargs -P $2 -L 1 bash -c 'one $0 $1 $2 $3'
