W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; S=$W/repo/ov_core/src; cd $W/research/review; mkdir -p o
F="-std=c++14 -O2 -I$S -I/usr/include/eigen3 -I/usr/include/opencv4"
for f in $S/track/ExposurePatch.cpp $S/track/TrackKLT.cpp $S/track/TrackBase.cpp $S/feat/Feature.cpp $S/feat/FeatureDatabase.cpp $S/utils/print.cpp test.cpp; do b=o/$(basename $f .cpp).o; [ $b -nt $f ] || g++ $F -c $f -o $b & done; wait
g++ o/*.o -o test -lopencv_core -lopencv_imgproc -lopencv_video -lopencv_calib3d -lopencv_features2d -lopencv_imgcodecs -lopencv_highgui -lboost_system -lboost_filesystem -lboost_date_time -lpthread
