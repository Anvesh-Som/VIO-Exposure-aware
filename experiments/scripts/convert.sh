#!/bin/bash
# run inside the container: convert.sh mocap-shake   (project converter + README section 5 settings)
source /opt/ros/galactic/setup.bash
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; T=$W/repo/project_tools/tumvie_galactic
in=$(dirname $(find $W/data/raw/$1 -type d -name left_images))
/usr/bin/python3 $T/convert_tumvie.py --input $in --sequence $1 --output $W/data/converted/$1
/usr/bin/python3 $T/verify_conversion.py $W/data/converted/$1
c=$W/data/converted/$1/config/estimator_config.yaml
sed -i -e 's/^init_window_time:.*/init_window_time: 2.0/' -e 's/^init_imu_thresh:.*/init_imu_thresh: 0.0/' -e 's/^init_dyn_use:.*/init_dyn_use: true/' \
  -e 's/^init_dyn_mle_max_time:.*/init_dyn_mle_max_time: 1.0/' $c
