# Record live ROS 2 topics to MCAP

Use this tool for live ROS 2 publishers on a simulator, a hardware-in-the-loop setup, or a physical payload. It runs the standard Jazzy rosbag2 recorder in the caller's ROS environment. Source ROS and any workspace that supplies custom message definitions. Standard message types require only the ROS installation with rosbag2 and the MCAP storage plugin.

Run the examples from the repository root. Choose a fresh output directory for each recording.

```bash
source /opt/ros/jazzy/setup.bash

# Common SLAM payload
./tools/rosbag_record/record.sh --output ./payload-bag --profile slam_payload

# Explicit selection for another publisher setup
./tools/rosbag_record/record.sh --output ./bench-bag \
  --topics /camera/image_raw /imu/data /laser/range
```

The bundled profile selects the payload image, CameraInfo, AHRS, raw IMU, range, and static transforms. Use exactly one of `--topics` or `--profile`. Profiles accept one absolute ROS topic name per line, with blank lines and `#` comments. Use a bundled profile name or a file path. Add the names advertised by your system for any optional XY navigation observations, altitude or pressure, velocity, ground truth, simulation clock, or estimator outputs. Selected topics can appear after recording starts. Check bag contents afterward, especially when a publisher may have been absent.

```bash
cp tools/rosbag_record/profiles/slam_payload.txt ./bench-topics.txt
# Example addition if this ROS system publishes a simulation clock
printf '%s\n' /clock >> ./bench-topics.txt
./tools/rosbag_record/record.sh --output ./extended-bag --profile ./bench-topics.txt
```

By default, rosbag2 selects subscription QoS from the discovered publishers. Use per-topic overrides when needed. This example uses a best-effort range subscriber.

```bash
cat > ./record-qos.yaml <<'YAML'
/payload/laser_range:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 10
YAML
./tools/rosbag_record/record.sh --output ./qos-bag --profile slam_payload \
  --qos-overrides ./record-qos.yaml
```

Press **Ctrl-C** in the recorder terminal and wait for it to exit and finalize the metadata. To inspect and play the recording, use a ROS domain without competing live publishers.

```bash
ros2 bag info ./payload-bag
ros2 bag play ./payload-bag
```

Message contents, including header stamps, frame IDs, and calibration, pass through unchanged. A sensor header carries acquisition time when the publisher sets it correctly. Bag record times normally reflect receipt and govern ordinary playback pacing. Check counts and timing against the source when completeness matters. Successful finalization alone gives no assurance of loss-free acquisition.

Use the [native converter](../../src/webot_package/webot_package/payload_ros.py) for deterministic MCAP generation from committed Webots traces. That converter stamps bag records with simulator availability time and keeps measurement time in the message headers. The live recorder receives ROS messages through DDS and uses rosbag2 timing.

## Prepare for VSLAM replay

Use [the reusable replay tool](../rosbag_replay/README.md) to inspect the bag. Copy and adapt its replay and topic YAML examples to the recorded names and message types. Select an estimator profile whose required inputs are present, including calibration and any required aiding streams. Set the replay config's `topics_config` to your topic mapping.

```bash
./tools/rosbag_replay/replay.sh --bag ./payload-bag --inspect
cp tools/rosbag_replay/config/uav_accelerator_b1.yaml ./replay-payload.yaml
cp tools/rosbag_replay/config/example_topics.yaml ./replay-payload-topics.yaml
# Edit both files as described above, including any relative paths moved by the copy.
"${EDITOR:-vi}" ./replay-payload.yaml ./replay-payload-topics.yaml
./tools/rosbag_replay/replay.sh --bag ./payload-bag --config ./replay-payload.yaml \
  --validate-only --output-dir ./payload-preflight
```

Use one playback clock owner and confirm the selected timeline is compatible with the acquisition stamps. When replaying a recorded `/clock`, omit generated-clock options. When using player-generated clock, exclude the recorded clock from playback and configure consumers to use simulation time.

A valid MCAP bag is one part of a [V1 SLAM dataset package](../../docs/contracts/ros2-uav-slam-dataset-contract-v1.md#3-package-layout). For V1, supply a versioned `dataset.yaml` and a rosbag2 directory at the relative path it declares. Supply calibration for advertised capabilities that require it, such as camera, attitude, raw IMU, range, or TF, and the event sidecar when declared or required for estimation intervals. Populate those files from actual experiment information.
