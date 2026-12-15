# Inspect the fixed-wing cruise in Webots and Plot2

Run from the repository root with a desktop display. If rebuilding the workspace, use the usual workspace build for `localslam` and `plot2` and source its overlay.

## Live Webots and Plot2

```bash
ROS_DOMAIN_ID=105 LIVE_CAPTURE=1 WEBOTS_MODE=realtime HOLD_PLOT=1 \
  bash docs/vslam-fw-a6a/replay.sh docs/vslam-fw-a6b0/capture.sh \
  .fw-a6b0-data/interactive-live 3 --standard-images
```

This starts the observer, LocalSLAM and Plot2 before the simulator. The rigid fixed wing starts airborne at 80 m ENU Z and 15 m/s. LocalSLAM enables at 3 s of simulation time. The camera pane displays the real sensor image. Blue dots are matched features and purple dots are matched anchors. The Robot Path and vertical views show estimated and registered payload ground-truth paths and present landmarks from LocalSLAM's map output. Press Enter in the terminal after the run to close Plot2.

## Replay the saved cruise or multirotor

```bash
ROS_DOMAIN_ID=103 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
  .fw-a6b0-data/cruise-bag .fw-a6b0-data/inspect-cruise 3 --standard-images
```

```bash
ROS_DOMAIN_ID=104 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
  .fw-a6a-data/multirotor-bag .fw-a6b0-data/inspect-multirotor 20 --standard-images
```

The bag supplies the simulation clock. Replay uses the same LocalSLAM profile and leaves the native capture unchanged. Plot2's latest-value error is asynchronous. For timestamp-matched numbers, run:

```bash
python3 docs/vslam-fw-a6b0/assess.py .fw-a6b0-data/cruise.jsonl .fw-a6b0-data/inspect-cruise
```
