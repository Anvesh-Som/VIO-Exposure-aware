W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; cd $W/research/review3
export OPENBLAS_NUM_THREADS=4; python3 chk.py
for s in mocap-shake mocap-shake2; do ls -la $W/runs/*/*-baseline-$s-22.txt; for f in $W/runs/*/*-baseline-$s-22.txt; do cmp $f b-$s.txt && echo same; done; cmp t-$s.txt $W/runs/blame_dev/v12-baseline~4,0+0.6,0-$s-22.txt && echo sameT; done
