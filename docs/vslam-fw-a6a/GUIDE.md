# Inspect FW-A6a in plot2

From the repository root, with the ROS Jazzy and locally built components available and a working desktop display, replay the preserved captures:

```bash
HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh .fw-a6a-data/fixed-bag .fw-a6a-data/inspect-fixed 2
HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh .fw-a6a-data/multirotor-bag .fw-a6a-data/inspect-multirotor 20
HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh .fw-a6a-data/fixed-bag .fw-a6a-data/inspect-delayed 2 --delayed
```

Run one command at a time. Press Enter in the terminal when finished inspecting the window. The final argument before any flag is the estimator enable time in simulation seconds. Plot2 receives odometry, path, landmarks and epoch-registered AHRS ground truth. Its on-screen error compares the latest values it received. Use the timestamp-matched summary for numerical assessment.

To regenerate the datasets and run the live DDS check:

```bash
bash docs/vslam-fw-a6a/capture.sh .fw-a6a-data/fresh
ROS_DOMAIN_ID=97 LIVE_CAPTURE=1 HOLD_PLOT=1 bash docs/vslam-fw-a6a/replay.sh \
    docs/vslam-fw-a6a/capture.sh .fw-a6a-data/inspect-live 2
python3 docs/vslam-fw-a6a/summarize.py .fw-a6a-data/inspect-fixed
```

The bag provides the simulation clock. The replay config loads LocalSLAM and plot2 only. Captures contain full native flight records, sensor images and MCAP files. Each replay directory retains the subscriber events, component logs and visual profile.
