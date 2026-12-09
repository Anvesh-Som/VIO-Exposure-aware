W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; cd $W/research/review3
B=$W/build/v13/run_offline_msckf; export OV_EXPOSURE_CONTROL=baseline
( for s in mocap-shake mocap-shake2; do
A="$W/data/converted/$s $W/data/raw/$s"
echo "OV_GATE_DUMP=t-$s.gate OV_BLAME=4,0 OV_EXPOSURE_NOISE=0.6,0 $B $A t-$s.txt 22 > t-$s.log 2>&1"
echo "OV_GATE_DUMP=b-$s.gate $B $A b-$s.txt 22 > b-$s.log 2>&1"
echo "OV_EXPOSURE_NOISE=0.6,0 $B $A g-$s.txt 22 > g-$s.log 2>&1"
echo "OV_BLAME=4,0 $B $A u-$s.txt 22 > u-$s.log 2>&1"
done ) | xargs -P 4 -I{} bash -c '{}'
