#!/usr/bin/env bash
# Apply a srcset (v0|v1|v2) into src/localslam without touching unrelated files.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
VAR="${1:?v0|v1|v2}"
SRC="$ROOT/artifacts/tmp/lslam-perf-i1c/srcsets/$VAR"
DST="$ROOT/src/localslam"
[[ -d "$SRC" ]] || { echo "missing $SRC"; exit 1; }

cp -a "$SRC/CMakeLists.txt" "$DST/CMakeLists.txt"
cp -a "$SRC/visual_profile.hpp" "$DST/src/visual_profile.hpp"
cp -a "$SRC/ekf_visual_update_With_validation.cpp" "$DST/src/ekf_visual_update_With_validation.cpp"
cp -a "$SRC/ekf_visual_update_WO_validation.cpp" "$DST/src/ekf_visual_update_WO_validation.cpp"

# hyp / batch helpers: present only when in srcset
if [[ -f "$SRC/ekf_visual_hyp_block.cpp" ]]; then
  cp -a "$SRC/ekf_visual_hyp_block.cpp" "$DST/src/ekf_visual_hyp_block.cpp"
  cp -a "$SRC/ekf_visual_hyp_block.hpp" "$DST/src/ekf_visual_hyp_block.hpp"
else
  rm -f "$DST/src/ekf_visual_hyp_block.cpp" "$DST/src/ekf_visual_hyp_block.hpp"
fi
if [[ -f "$SRC/ekf_visual_batch_block.cpp" ]]; then
  cp -a "$SRC/ekf_visual_batch_block.cpp" "$DST/src/ekf_visual_batch_block.cpp"
  cp -a "$SRC/ekf_visual_batch_block.hpp" "$DST/src/ekf_visual_batch_block.hpp"
else
  rm -f "$DST/src/ekf_visual_batch_block.cpp" "$DST/src/ekf_visual_batch_block.hpp"
fi

# Tests: keep both in tree for V2; for V0/V1 CMake may omit targets
echo "applied $VAR -> src/localslam"
