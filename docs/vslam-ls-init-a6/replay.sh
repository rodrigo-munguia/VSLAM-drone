#!/usr/bin/env bash
set -eo pipefail
case "${1:?select E1 or E3}" in
    E1) navigation=(--pre-enable-xy) ;;
    E3) navigation=(--navigation-aiding-seconds 7) ;;
    *) exit 2 ;;
esac
output=${2:?pass a fresh output directory}
bash docs/vslam-fw-a6a/replay.sh .fw-a6b0-data/cruise-bag "$output" 3 \
    --standard-images "${navigation[@]}"
