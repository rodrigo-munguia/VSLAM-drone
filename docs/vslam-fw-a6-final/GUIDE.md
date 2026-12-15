# Inspect the disturbed fixed-wing flights in Webots and Plot2

Run from the repository root with a working desktop, ROS Jazzy and the built workspace. Run one interactive command at a time. Press Enter in the terminal after playback to close Plot2.

## Replay the preserved flights

```bash
ROS_DOMAIN_ID=121 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
  .fw-a6-final-data/rigid/flight-bag .fw-a6-final-data/inspect-rigid \
  4 --standard-images --navigation-aiding-default
```

```bash
ROS_DOMAIN_ID=121 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
  .fw-a6-final-data/stabilized/flight-bag .fw-a6-final-data/inspect-stabilized \
  4 --standard-images --navigation-aiding-default
```

Plot2 shows camera pixels and matched LocalSLAM features and anchors, its estimated path and local map, and registered truth at the payload AHRS origin. The displayed latest-value position error is asynchronous. The report uses errors matched by acquisition stamp.

## Launch Webots and Plot2 together

These commands create new datasets. The primary quantitative evidence was collected by capture and replay.

```bash
ROS_DOMAIN_ID=123 LIVE_CAPTURE=1 LIVE_PLATFORM=rigid WEBOTS_MODE=realtime HOLD_PLOT=1 \
  bash docs/vslam-fw-a6a/replay.sh docs/vslam-fw-a6-final/capture.sh \
  .fw-a6-final-data/live-rigid 4 --standard-images --navigation-aiding-default
```

```bash
ROS_DOMAIN_ID=124 LIVE_CAPTURE=1 LIVE_PLATFORM=stabilized WEBOTS_MODE=realtime HOLD_PLOT=1 \
  bash docs/vslam-fw-a6a/replay.sh docs/vslam-fw-a6-final/capture.sh \
  .fw-a6-final-data/live-stabilized 4 --standard-images --navigation-aiding-default
```

The observer reads the production aiding duration directly from LocalSLAM. Enable is planned for 4.000 s and XY publication stops at 7.000 s. Use fresh output directories on subsequent runs.

## Reproduce preflight and analysis

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}"
bash docs/vslam-fw-a6-final/capture.sh .fw-a6-final-data/preflight-check rigid --dry-run
python3 docs/vslam-fw-a6-final/feasibility.py
python3 docs/vslam-fw-a6-final/assess.py
```
