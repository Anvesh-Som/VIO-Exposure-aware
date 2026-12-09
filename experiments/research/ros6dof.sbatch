#!/bin/bash
#SBATCH --job-name=vio-ros --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=8 --mem=16G --time=00:15:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/ros6dof_%j.log
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208
C="apptainer exec --bind /fs/gamma-projects $W/env/vio.sif"
for m in orig_baseline full; do $C bash $W/scripts/run_ros.sh mocap-6dof $m $W/runs/ros_mocap-6dof_${m}_half 0.5; done
$C python3 $W/scripts/eval_pair.py $W/data/converted/mocap-6dof/groundtruth_imu.tum $W/runs/ros_mocap-6dof_orig_baseline_half $W/runs/ros_mocap-6dof_full_half
