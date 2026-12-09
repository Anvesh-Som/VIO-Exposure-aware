#!/bin/bash
#SBATCH --job-name=vio-other --partition=gamma --account=gamma --qos=gamma-huge-long --cpus-per-task=5 --mem=16G --time=03:00:00
#SBATCH --output=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/logs/other_%j.log
export W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208
get() { x=$W/data/other/$1; mkdir -p $x; cd $W
  if [[ $1 == tumvi* ]]; then s=${1#tumvi-}; curl -sfL https://cdn3.vision.in.tum.de/tumvi/exported/euroc/512_16/dataset-${s}_512_16.tar | tar x -C $x --exclude='*/cam1/*' --exclude='*/dso/*' || exit 1; c=tum_vi
  else s=${1#uzh-}; curl -sfL http://rpg.ifi.uzh.ch/datasets/uzh-fpv-newer-versions/v3/indoor_forward_${s}_snapdragon_with_gt.zip -o $x/a.zip && unzip -q $x/a.zip -d $x && rm $x/a.zip || exit 1; c=uzhfpv_indoor; fi
  apptainer exec --bind /fs/gamma-projects $W/env/vio.sif python3 -I $W/research/other_data.py $1 $x $W/repo/config/$c; }
export -f get; printf '%s\n' tumvi-slides1 tumvi-slides2 tumvi-room1 uzh-9 uzh-10 | xargs -P 5 -I{} bash -c 'get {}'; date
