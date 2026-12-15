#!/usr/bin/env bash
set -eo pipefail
tag=${1:?rigid, stabilized, or cruise}
out=${2:?fresh output directory}
case "$tag" in
    rigid|stabilized) bag=".fw-a6-final-data/$tag/flight-bag"; enable=4 ;;
    cruise) bag=.fw-a6b0-data/cruise-bag; enable=3 ;;
    *) exit 2 ;;
esac
mkdir -p "$out"
export LSLAM_DYNAMIC_DIAG=1 LSLAM_DYNAMIC_DIAG_PATH="$(realpath "$out")/state.csv"
bash docs/vslam-fw-a6a/replay.sh "$bag" "$out" "$enable" \
   --standard-images --navigation-aiding-default
