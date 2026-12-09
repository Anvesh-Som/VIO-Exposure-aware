#!/bin/bash
# run inside the container: colcon build of the ROS 2 workspace
source /opt/ros/galactic/setup.bash
cd /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/ws
colcon build --packages-up-to ov_msckf --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
