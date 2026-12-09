#!/bin/bash
#SBATCH --job-name=vio-cpu --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=16 --mem=32G --time=00:40:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/cpu_%j.log
# cpu.sbatch <command...> inside the container
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208
apptainer exec --bind /fs/gamma-projects $W/env/vio.sif "$@"
