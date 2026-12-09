#!/bin/bash
#SBATCH --job-name=vio-fresh --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=32 --mem=64G --time=03:00:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/fresh_%j.log
W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; export W
export C="apptainer exec --bind /fs/gamma-projects $W/env/vio.sif"
get() { s=$1; d=$W/data/raw/$s; mkdir -p $d/x; curl -sf https://tumevent-vi.vision.in.tum.de/$s/$s-vi_gt_data.tar.gz | tar xz -C $d/x --exclude='*right_images*' || exit 1
  i=$(dirname $(find $d/x -type d -name left_images)); mv $i/left_images $i/imu_data.txt $i/mocap_data.txt $d/
  $C /usr/bin/python3 $W/repo/project_tools/tumvie_galactic/convert_tumvie.py --input $d --sequence $s --output $W/data/converted/$s --prepare-only
  sed -i -e 's/^init_window_time:.*/init_window_time: 2.0/' -e 's/^init_imu_thresh:.*/init_imu_thresh: 0.0/' -e 's/^init_dyn_use:.*/init_dyn_use: true/' -e 's/^init_dyn_mle_max_time:.*/init_dyn_mle_max_time: 1.0/' $W/data/converted/$s/config/estimator_config.yaml
  echo "$s images $(ls $d/left_images | grep -c jpg) gt rows $(wc -l < $d/mocap_data.txt)"; }
export -f get
Q="running-easy running-hard skate-easy skate-hard"
printf '%s\n' $Q | xargs -P 4 -I{} bash -c 'get {}'; date
for s in $Q; do diff $W/data/converted/mocap-shake/config/estimator_config.yaml $W/data/converted/$s/config/estimator_config.yaml | grep '^>'; done
(for k in 22 25 28 31 34 37 40 43; do for s in $Q; do for m in baseline isotropic gyro%10 gyro+0.6,0.1%10 gyro+0.6,0.3%10; do echo v5 $m $s $k; done; done; done) > $W/research/fresh.list
$C bash $W/research/batch.sh fresh 32 < $W/research/fresh.list; date
$C python3 $W/research/evaluate.py $W/runs/fresh
