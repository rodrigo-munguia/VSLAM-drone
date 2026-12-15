# Inspect the corrected yaw-boundary behavior in Plot2

From the repository root, use the rebuilt LocalSLAM workspace and a desktop display. These commands use the original FW-A6-FINAL bags, production three-second Mode 2 aiding, and the established sensor and estimator profile. Use fresh output directories and run one at a time.

```bash
ROS_DOMAIN_ID=126 HOLD_PLOT=1 bash docs/vslam-ls-jump-a1/replay.sh \
  rigid .ls-jump-a1-data/inspect-rigid
```

```bash
ROS_DOMAIN_ID=126 HOLD_PLOT=1 bash docs/vslam-ls-jump-a1/replay.sh \
  stabilized .ls-jump-a1-data/inspect-stabilized
```

The corrected runs show actual imagery, matched features and anchors, public odometry, registered payload AHRS truth and the local landmark map. Watch 29–34 s and 108–113 s. Press Enter after playback to close Plot2. The current executable contains the correction. The recorded pre-correction Plot2 view and original estimator evidence are available from the [report](REPORT.md).

To stop playback shortly after the first former jump, prepend `REPLAY_UNTIL=34` and choose a fresh output directory. To inspect the straight-cruise regression:

```bash
ROS_DOMAIN_ID=127 HOLD_PLOT=1 bash docs/vslam-ls-jump-a1/replay.sh \
  cruise .ls-jump-a1-data/inspect-cruise
```

The replay script writes `state.csv` and `state.csv.attitude.csv` in the selected directory. Plot2's latest-value error display is asynchronous. The report uses timestamp-matched comparisons.
