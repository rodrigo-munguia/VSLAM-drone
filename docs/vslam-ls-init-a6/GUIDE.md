# Replay the two historical velocity experiments in Plot2

From the repository root, build or source the workspace containing the updated LocalSLAM component. Use a desktop display and one isolated ROS domain at a time. Both commands read the preserved FW-A6b.0 cruise bag.

```bash
ROS_DOMAIN_ID=111 HOLD_PLOT=1 bash docs/vslam-ls-init-a6/replay.sh E1 .ls-init-a6-data/inspect-E1
```

```bash
ROS_DOMAIN_ID=112 HOLD_PLOT=1 bash docs/vslam-ls-init-a6/replay.sh E3 .ls-init-a6-data/inspect-E3
```

E1 sends ideal synthetic XY through the pre-enable interval. E3 uses the same recorded payload AHRS truth and continues the XY stream until the 10.000 s cutoff. Both enable LocalSLAM at 3.000 s. Plot2 shows recorded camera pixels, matched LocalSLAM features and anchors, the estimated path, registered payload ground truth, and landmarks. Press Enter in the terminal to close Plot2 after playback.

To capture the initial-state diagnostics in a short replay, run:

```bash
REPLAY_UNTIL=4 ROS_DOMAIN_ID=116 bash docs/vslam-ls-init-a6/replay.sh E1 .ls-init-a6-data/inspect-E1-state
REPLAY_UNTIL=4 ROS_DOMAIN_ID=116 bash docs/vslam-ls-init-a6/replay.sh E3 .ls-init-a6-data/inspect-E3-state
```

To regenerate the analysis from the saved reference and updated outputs:

```bash
python3 docs/vslam-ls-init-a6/regression_study.py docs/vslam-ls-init-a6/regression.json
python3 docs/vslam-ls-init-a6/assess.py \
  .fw-a6b0-data/cruise-replay .ls-init-a6-data/E1 \
  .fw-a6b1a-data/mode2 .ls-init-a6-data/E3
```
