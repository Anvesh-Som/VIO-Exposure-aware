#!/usr/bin/env bash
set -euo pipefail
if [[ $# -ne 1 ]]; then
  echo 'Usage: bash tests/run_smoke.sh /ws/src/open_vins' >&2
  exit 2
fi
repository=$(realpath "$1")
test_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build_dir=$(mktemp -d)
trap 'rm -rf "$build_dir"' EXIT
read -r -a opencv_flags <<< "$(pkg-config --cflags --libs opencv4)"
g++ -std=c++14 -O1 -pthread -I "$repository/ov_core/src" -I /usr/include/eigen3 \
  "$repository/ov_core/src/track/ExposurePatch.cpp" "$test_dir/test_diagnostics.cpp" \
  "${opencv_flags[@]}" -o "$build_dir/test_diagnostics"
"$build_dir/test_diagnostics"
