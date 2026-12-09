cd /fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research/review2; g++ -O2 -std=c++14 -I/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/repo/ov_core/src -I/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/repo/ov_init/src -I/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/repo/ov_msckf/src -I/usr/include/eigen3 $(pkg-config --cflags opencv4) syn2.cpp -o syn2 -L/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/build/v9 -lov_msckf_lib -Wl,-rpath,/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/build/v9 $(pkg-config --libs opencv4) -lboost_system -lboost_filesystem -lboost_thread -lboost_date_time -lpthread || exit 1
I=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/data/raw/mocap-6dof/left_images/00100.jpg
while read a; do for m in relink; do echo "== $m $a"; OV_EXPOSURE_CONTROL=$m ./syn2 $I $a 2>/dev/null; done; done <<X
0.3 0.2 0.1 0.3 0.001 0.001
1.5 1.0 0.5 0.5 0.002 0.012
2.5 2.0 1 0.5 0.004 0.012
3.5 -2.0 2 0.5 0.003 0.008
0.5 0.5 6 0.5 0.003 0.010
1.5 1.0 0.5 0.5 0.012 0.002
2.5 2.0 1 0.5 0.010 0.003
1.5 1.0 0.5 0.5 0.012 0.012
2 -1 3 0 0.002 0.010
X
