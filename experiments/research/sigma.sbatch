#!/bin/bash
#SBATCH --job-name=vio-sigma --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=32 --mem=64G --time=01:00:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/sigma_%j.log
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; C="apptainer exec --bind /fs/gamma-projects $W/env/vio.sif"; s=skate-easy
$C /usr/bin/python3 $W/repo/project_tools/tumvie_galactic/convert_tumvie.py --input $W/data/raw/$s --sequence $s --output $W/data/converted/$s --prepare-only
sed -i -e 's/^init_window_time:.*/init_window_time: 2.0/' -e 's/^init_imu_thresh:.*/init_imu_thresh: 0.0/' -e 's/^init_dyn_use:.*/init_dyn_use: true/' -e 's/^init_dyn_mle_max_time:.*/init_dyn_mle_max_time: 1.0/' $W/data/converted/$s/config/estimator_config.yaml
(for k in 22 25 28 31 34 37 40 43; do for s in running-easy running-hard skate-easy skate-hard mocap-shake mocap-shake2 mocap-desk mocap-desk2 mocap-6dof mocap-3d-trans mocap-1d-trans; do for m in baseline isotropic baseline+2,0 baseline+3,0; do echo v5 $m $s $k; done; done
 for m in gyro%10 gyro+0.6,0.1%10 gyro+0.6,0.3%10; do echo v5 $m skate-easy $k; done; done) > $W/research/sigma.list
$C bash $W/research/batch.sh sigma 32 < $W/research/sigma.list; $C python3 $W/research/evaluate.py $W/runs/sigma
