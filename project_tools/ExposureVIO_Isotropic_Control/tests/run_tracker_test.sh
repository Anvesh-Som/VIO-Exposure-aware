#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 ]]; then
  echo 'Usage: bash tests/run_tracker_test.sh /ws/src/open_vins' >&2
  exit 2
fi
repository=$(realpath "$1")
test_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT
read -r -a opencv_flags <<< "$(pkg-config --cflags --libs opencv4)"
g++ -std=c++14 -O1 -pthread -DROS_AVAILABLE=0 \
  -I "$repository/ov_core/src" -I /usr/include/eigen3 \
  "$test_dir/test_tracker.cpp" \
  "$repository/ov_core/src/track/TrackKLT.cpp" \
  "$repository/ov_core/src/track/TrackBase.cpp" \
  "$repository/ov_core/src/track/ExposurePatch.cpp" \
  "$repository/ov_core/src/feat/Feature.cpp" \
  "$repository/ov_core/src/feat/FeatureDatabase.cpp" \
  "$repository/ov_core/src/utils/print.cpp" \
  "${opencv_flags[@]}" -o "$build_dir/test_tracker"
for mode in baseline isotropic; do
  env -u OV_EXPOSURE_DEBUG_DIR OV_EXPOSURE_CONTROL="$mode" \
    "$build_dir/test_tracker" "$build_dir/$mode.csv"
done
python3 - "$build_dir" <<'PY'
from pathlib import Path
import sys,numpy as np
p=Path(sys.argv[1])
b=np.genfromtxt(p/'baseline.csv',delimiter=',',skip_header=1)
i=np.genfromtxt(p/'isotropic.csv',delimiter=',',skip_header=1)
assert len(b)>20 and b.shape==i.shape
assert np.array_equal(b[:,:4],i[:,:4]),'Feature IDs/times/coordinates differ'
assert np.all(b[:,4:]==0),'Baseline changed covariance'
assert np.all(i[:,5]==0) and np.array_equal(i[:,4],i[:,6]),'Non-isotropic covariance'
weighted=i[:,4]>0
assert weighted.any() and (~weighted).any()
assert np.all((i[weighted,4]>=4)&(i[weighted,4]<=25))
print('PASS:',len(b),'observations; identical coordinates;',int(sum(weighted)),'isotropically weighted')
PY
