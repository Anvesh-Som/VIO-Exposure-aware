#!/bin/bash
#SBATCH --job-name=vio-repro --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=16 --mem=48G --time=01:00:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/repro_%j.log
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208
C="apptainer exec --bind /fs/gamma-projects $W/env/vio.sif"
date; hostname
$C bash $W/scripts/build_ws.sh || exit 1
printf '%s\n' mocap-shake mocap-6dof mocap-shake2 mocap-desk mocap-desk2 mocap-3d-trans mocap-1d-trans | xargs -P 7 -I{} $C bash $W/scripts/convert.sh {}
date
# sequential playback: one estimator at a time
for s in mocap-6dof mocap-shake; do for m in orig_baseline full; do $C bash $W/scripts/run_ros.sh $s $m $W/runs/ros_${s}_${m}_r1 1.0; done; done
for m in baseline isotropic; do $C bash $W/scripts/run_ros.sh mocap-shake $m $W/runs/ros_mocap-shake_${m}_slow 0.2; done
G=$W/data/converted
$C python3 $W/scripts/eval_pair.py $G/mocap-6dof/groundtruth_imu.tum $W/runs/ros_mocap-6dof_orig_baseline_r1 $W/runs/ros_mocap-6dof_full_r1
$C python3 $W/scripts/eval_pair.py $G/mocap-shake/groundtruth_imu.tum $W/runs/ros_mocap-shake_orig_baseline_r1 $W/runs/ros_mocap-shake_full_r1
$C python3 $W/scripts/eval_pair.py $G/mocap-shake/groundtruth_imu.tum $W/runs/ros_mocap-shake_baseline_slow $W/runs/ros_mocap-shake_isotropic_slow
date
