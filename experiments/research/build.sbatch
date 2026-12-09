#!/bin/bash
#SBATCH --job-name=vio-build --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=16 --mem=32G --time=00:30:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/build_%j.log
# build.sbatch <source tree> <build dir name> [extra CXX flags]
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208
apptainer exec --bind /fs/gamma-projects $W/env/vio.sif bash -c "cmake -S $W/$1/ov_msckf -B $W/build/$2 -DENABLE_ROS=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS='$3' && cmake --build $W/build/$2 --target run_offline_msckf -j 16"
