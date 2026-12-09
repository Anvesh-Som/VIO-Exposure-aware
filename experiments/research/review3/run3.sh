W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; cd $W/research/review3
for s in mocap-shake mocap-shake2; do $W/build/stock/run_offline_msckf $W/data/converted/$s $W/data/raw/$s s-$s.txt 22 >s-$s.log 2>&1 & done; OPENBLAS_NUM_THREADS=2 python3 nees.py; wait
for s in mocap-shake mocap-shake2; do cmp s-$s.txt b-$s.txt && echo stock same; done
