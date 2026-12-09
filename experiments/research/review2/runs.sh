W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208; R=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208/research/review2/out
job(){ # name build conf seq env...
 n=$1; b=$2; c=$3; s=$4; st=$5; shift 5; env "$@" $W/build/$b/run_offline_msckf $c/$s $W/data/raw/$s $R/$n.txt $st > $R/$n.log 2>&1; }
export -f job; export W R
D=$W/data/converted; S=$W/configs/stereo
{ for b in v7 v9; do for s in mocap-shake mocap-desk; do
 for m in baseline isotropic full gyro cross gyroiso coord; do echo "$b-$s-$m $b $D $s 22 OV_EXPOSURE_CONTROL=$m"; done
 for p in gate weight; do echo "$b-$s-iso$p $b $D $s 22 OV_EXPOSURE_CONTROL=isotropic OV_EXPOSURE_SPLIT=$p"; done
 echo "$b-$s-noise $b $D $s 22 OV_EXPOSURE_CONTROL=baseline OV_EXPOSURE_NOISE=.6,.3 OV_FAST_ACTIVE=10"; done; done
 for s in mocap-shake mocap-6dof; do
 echo "st-$s-base v9 $S $s 22 OV_EXPOSURE_CONTROL=baseline"
 echo "st-$s-dump v9 $S $s 22 OV_EXPOSURE_CONTROL=baseline OV_GATE_DUMP=$R/st-$s.gate"
 echo "st-$s-basegate v9 $S $s 22 OV_EXPOSURE_CONTROL=baseline OV_EXPOSURE_SPLIT=gate"
 echo "st-$s-fast v9 $S $s 22 OV_EXPOSURE_CONTROL=baseline OV_FAST_ACTIVE=10"
 echo "st-$s-relink v9 $S $s 22 OV_EXPOSURE_CONTROL=relink"
 echo "st-$s-iso v9 $S $s 22 OV_EXPOSURE_CONTROL=isotropic OV_EXPOSURE_DEBUG_DIR=$R/dbg-$s"
 for p in gate weight; do echo "st-$s-iso$p v9 $S $s 22 OV_EXPOSURE_CONTROL=isotropic OV_EXPOSURE_SPLIT=$p OV_GATE_DUMP=$R/st-$s-$p.gate"; done
 echo "re-$s v9 $D $s 22 OV_EXPOSURE_CONTROL=relink OV_EXPOSURE_DEBUG_DIR=$R/dbgre-$s OV_GATE_DUMP=$R/re-$s.gate"
 echo "re2-$s v9 $D $s 22 OV_EXPOSURE_CONTROL=relink"
 done; } > $R/jobs
mkdir -p $R/dbg-mocap-shake $R/dbg-mocap-6dof $R/dbgre-mocap-shake $R/dbgre-mocap-6dof
xargs -P 8 -L 1 bash -c 'job "$@"' _ < $R/jobs
