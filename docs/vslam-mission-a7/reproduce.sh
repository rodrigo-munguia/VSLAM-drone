#!/usr/bin/env bash
# Run from repository root. A7_RUN_DIR may point at the existing campaign.
set -eo pipefail
root=${A7_RUN_DIR:-/tmp/vslam-mission-a7-reproduction}
a6a=${A7_A6A_DIR:-/tmp/mission-a6a}
c1=${A7_A6B2_DIR:-/tmp/mission-a6b2/c1}
a6c=${A7_A6C_DIR:-/tmp/mission-a6c}
dest=${A7_ARTIFACT_DIR:-"$root/artifacts"}
d=docs/vslam-mission-a7
c=docs/contracts/examples
a=docs/vslam-mission-a4a
e=docs/vslam-mission-a4e
b=docs/vslam-mission-a3b
north=docs/vslam-mission-a4c/north-authority.mission.json
fixed=docs/vslam-mission-a4d/h3.profile.json
tangent=docs/vslam-mission-a5/tangent-5.profile.json
fw=$c/fw-forward.profile.json
export PYTHONPATH="src/webot_package${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1

fly() {
  local name=$1 mission=$2 profile=$3
  shift 3
  test ! -e "$root/$name.log"
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --mode fast --no-rendering --log "$root/$name.log" "$@" > "$root/$name.console" 2>&1
}
mc() { fly "$@" --configuration mc-continuous; }
wing() { fly "$@"; }

analyze() {
  local name=$1 kind=$2 source_path=${3:-}
  shift 3
  local input=${source_path:-"$root/$name.log"} case_dir="$root/normalized/$name"
  local options=(--log "$input")
  if [[ -f "$input.manifest.json" ]]; then options+=(--manifest "$input.manifest.json"); fi
  mkdir -p "$case_dir"
  python3 -m webot_package.mission_results "${options[@]}" "$@" \
    --summary "$case_dir/common.json" --states "$case_dir/states.jsonl" \
    --intervals "$case_dir/intervals.jsonl" --events "$case_dir/events.jsonl"
  python3 tools/analysis/characterize_mission_motion.py \
    --summary "$case_dir/common.json" --states "$case_dir/states.jsonl" --intervals "$case_dir/intervals.jsonl" \
    --kind "$kind" --output "$case_dir/motion.json" --series "$case_dir/series.json"
  python3 tools/analysis/verify_mission_motion.py "$case_dir" > "$case_dir/acceptance.json"
}

mkdir -p "$root"
case "${1:-}" in
  flights)
    source /opt/ros/jazzy/setup.bash
    source install/local_setup.bash
    mc north-fixed "$north" "$fixed"
    mc north-tangent "$north" "$tangent"
    wing north-fw10 "$north" "$d/fw-10.profile.json"
    wing north-fw15 "$north" "$fw"
    wing north-fw20 "$north" "$b/fw-20.profile.json"
    wing north-fw25 "$north" "$b/fw-25.profile.json"
    mc track-fixed "$c/earth-racetrack.mission.json" "$fixed"
    mc track-tangent "$c/earth-racetrack.mission.json" "$tangent"
    wing track-fw15 "$c/earth-racetrack.mission.json" "$fw"
    mc r30-left-tangent "$e/left30-two-laps.mission.json" "$tangent"
    mc r30-left-fixed "$e/left30-two-laps.mission.json" "$fixed"
    mc r30-right-fixed "$e/right30-two-laps.mission.json" "$fixed"
    mc r65-tangent "$a/left65.mission.json" "$tangent"
    mc r65-fixed "$a/left65.mission.json" "$fixed"
    wing r65-fw15 "$a/left65.mission.json" "$fw"
    wing r65-fw20 "$a/left65.mission.json" "$b/fw-20.profile.json"
    wing r160-fw25 "$b/circuit-25.mission.json" "$b/fw-25.profile.json" \
      --environment earth_aerial_a3d0_380_extended.wbt
    ;;
  analysis)
    for n in north-fixed north-tangent north-fw10 north-fw15 north-fw20 north-fw25; do analyze "$n" straight ""; done
    for n in track-fixed track-tangent track-fw15 r160-fw25; do analyze "$n" composite ""; done
    for n in r30-left-tangent r30-left-fixed r30-right-fixed r65-tangent r65-fixed r65-fw15 r65-fw20; do
      analyze "$n" orbit ""
    done
    analyze rectangle-fixed composite "$c1/rectangle-fixed.jsonl" --mission "$c/earth-rectangle.mission.json"
    analyze rectangle-tangent composite "$c1/rectangle-tangent.jsonl" --mission "$c/earth-rectangle.mission.json"
    analyze rectangle-fw15 composite "$a6a/fw-runner.jsonl"
    analyze r30-right-tangent orbit "$c1/orbit.jsonl" --mission "$e/right30-two-laps.mission.json"
    analyze inclined inclined "$a6c/fresh-inclined.log"
    analyze mixed mixed "$c1/mixed-control.jsonl"
    analyze mixed-repeat mixed "$c1/mixed-repeat.jsonl"
    analyze multi mixed "$c1/multi.jsonl"
    analyze reversal mixed "$c1/tangent.jsonl"
    cmp "$c1/mixed-control.jsonl" "$c1/mixed-repeat.jsonl"
    cmp "$a6a/fw-direct.jsonl" "$a6a/fw-runner.jsonl"
    for name in states.jsonl intervals.jsonl events.jsonl motion.json; do
      cmp "$root/normalized/mixed/$name" "$root/normalized/mixed-repeat/$name"
    done
    python3 tools/analysis/publish_mission_motion.py "$root/normalized" "$dest"
    ;;
  *)
    echo "Usage: bash $0 {flights|analysis}" >&2
    exit 2
    ;;
esac
