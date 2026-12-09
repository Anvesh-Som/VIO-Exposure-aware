#!/bin/bash
# 1) timing, one run at a time; 2) our full method on the agent's synthetic-blur images (one fixed setting, no tuning)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
for i in 1 2 3; do for m in base ours; do ( [ $m = ours ] && export OV_BLAME=4,0 OV_EXPOSURE_NOISE=0.6,0.065
 a=$(date +%s.%N); OV_EXPOSURE_CONTROL=baseline /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/build/v14/run_offline_msckf /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/configs/imutumvi/mocap-6dof /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/data/raw/mocap-6dof /tmp/$$.txt 22 >/dev/null 2>&1; echo "TIME $m $(echo "$(date +%s.%N)-$a" | bc)" ); done; done
bash /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research/batch.sh slides_exp 16 < /fs/gamma-projects/FFD3D/Junhui/vio_slides/ours_blur.list; echo finished
