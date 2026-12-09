#!/bin/bash
#SBATCH --job-name=vio-conv --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=8 --mem=24G --time=00:20:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/conv_%j.log
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208
C="apptainer exec --bind /fs/gamma-projects $W/env/vio.sif"
G=$W/data/converted
$C bash $W/scripts/run_ros.sh mocap-6dof full $W/runs/ros_mocap-6dof_full_r2 1.0
$C python3 $W/scripts/eval_pair.py $G/mocap-6dof/groundtruth_imu.tum $W/runs/ros_mocap-6dof_orig_baseline_r1 $W/runs/ros_mocap-6dof_full_r2
printf '%s\n' mocap-shake2 mocap-desk2 mocap-3d-trans mocap-1d-trans | xargs -P 4 -I{} $C bash $W/scripts/convert.sh {}
