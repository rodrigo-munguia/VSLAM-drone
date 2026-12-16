# A1 validation

**PASS** on the installed ROS 2 Jazzy CLI. Before implementation, `ros2 bag record --help` confirmed `-o`, `-s mcap`, `--topics`, and `--qos-profile-overrides-path`. The live run used a temporary directory, domain 157 and localhost discovery. The initial sandboxed attempt could not open DDS sockets. The successful run used authorized local execution with `ROS_LOG_DIR` in the temporary directory.

| Selection | MCAP messages | Metadata after SIGINT | Ordinary playback |
|---|---:|---|---|
| Explicit topic list | 29 | Finalized | Passed |
| Bundled `slam_payload` profile | 14 | Finalized | Passed |

Each bag contained `/payload/laser_range` as `sensor_msgs/msg/Range` with CDR. During playback, after stopping the live publisher, a subscriber received the original stamp (123 s, 456 ns), frame ID (`smoke_laser`), and min/max/measured ranges (0.25, 30.0 and 4.25 m). The other profile topics had no publishers in this test. Both recordings used a best-effort QoS override. The commands also verified the existing output path, empty topic list, missing profile, missing QoS file, missing output argument and missing ROS CLI errors.

## Smoke commands

Run from the repository root. The timed recording sends the same SIGINT used by Ctrl-C. The smoke checks inspected `metadata.yaml` and parsed the echoed playback messages to verify the fields above.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=157 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
tmp=$(mktemp -d)
export ROS_LOG_DIR="$tmp/ros-logs"

cat > "$tmp/qos.yaml" <<'YAML'
/payload/laser_range:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 10
YAML

ros2 topic pub -r 10 --qos-reliability best_effort /payload/laser_range sensor_msgs/msg/Range \
  '{header: {stamp: {sec: 123, nanosec: 456}, frame_id: smoke_laser}, min_range: 0.25, max_range: 30.0, range: 4.25}' &
publisher=$!

rec=tools/rosbag_record/record.sh
timeout -s INT -k 4 4 "$rec" --output "$tmp/explicit" --topics /payload/laser_range \
  --qos-overrides "$tmp/qos.yaml"
timeout -s INT -k 4 4 "$rec" --output "$tmp/profile" --profile slam_payload \
  --qos-overrides "$tmp/qos.yaml"

kill -INT "$publisher"
wait "$publisher" || true
for mode in explicit profile; do
  ros2 bag info "$tmp/$mode"
  ros2 topic echo /payload/laser_range sensor_msgs/msg/Range --once --timeout 8 \
    --qos-reliability best_effort &
  listener=$!
  timeout -s INT -k 2 7 ros2 bag play "$tmp/$mode" --delay 1 </dev/null
  wait "$listener"
done
"$rec" --output "$tmp/explicit" --topics /payload/laser_range  # expected exit 2
```

Files added under `tools/rosbag_record/` were `record.sh`, `profiles/slam_payload.txt`, `README.md`, and this report. The smoke used one standard message stream and ordinary rosbag2 playback. It establishes basic recording and playback, with full payload throughput and V1 dataset preflight outside the smoke scope. No simulator or estimator processes ran.
