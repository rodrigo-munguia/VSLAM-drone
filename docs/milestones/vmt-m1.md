# VMT-M1: independent Visual Marker Tracking

**Date:** 2026-12-24. **Design:** [VMT-DESIGN-001 v3.3](../design/visual-marker-tracking.md).
**Usage:** [operator guide](../guides/vmt-usage.md).

VMT-M1 is the first complete version of VMT as an independent module: marker detection,
localization, persistent tracking, ROS reporting and start/stop control, with a Webots
benchmark. It does not depend on LocalSLAM, GlobalSLAM or NAM. UAV Accelerator
integration is deferred.

## What it includes

- **Front-end:** multi-marker ArUco detection with geometry-adaptive corner refinement.
- **Localization:** IPPE square PnP with geometry-dependent covariance, using the camera
  pose interpolated at the image time.
- **Estimator:** one EKF per marker with a direct position and quaternion state, planar
  ambiguity handling and an NIS gate.
- **Lifecycle:** evidence-based confirmation (policy G), Tentative recovery and
  expiration, and Confirmed tracks that persist between visits.
- **Navigation uncertainty:** optional constant horizontal and vertical terms.
- **ROS 2:** continuous `vision_msgs/Detection3DArray` output, diagnostics, and the
  `/vmt/track_markers` action. The core library `vmt_core` has no ROS dependency.
- **Benchmark:** Webots world, twelve-marker catalogue, three-lap oval, launcher and RViz.

## Accepted configurations

| Use | Files in `src/vmt/config/` |
|---|---|
| Accurate navigation | `vmt_benchmark_params.yaml` |
| 0.50 m horizontal noise | plus `vmt_noisy_nav_overlay.yaml` |
| Action-controlled | plus `vmt_action_control_overlay.yaml` |

`vmt_dev_params.yaml` holds generic defaults. The benchmark file differs intentionally in
marker size, Tentative expiration and publication, and visualization.

## Results

**Controlled simulation only. These figures do not predict real-hardware performance.**
Each column is one three-lap oval flight with a verified landing.

| | Ideal navigation (A8b5b1) | 0.50 m noise, compensated (A8c2) | Start/stop control (A7c) |
|---|---|---|---|
| Markers Confirmed at the end | 12 of 12 | 12 of 12 | 12 of 12 |
| Observations used by the EKF | 98.5% | 98.7% | not evaluated |
| Position RMSE | 0.026 m | 0.137 m | not evaluated |
| Final position error, max | 0.014 m | 0.147 m | 0.014 m (min 0.004 m) |
| Final orientation error, max | 0.82° | 0.50° | not evaluated |
| Estimator resets | 0 | 0 | 0 |

- **Noise** is independent per sample and per horizontal axis; altitude and attitude were ideal.
  Without compensation the same noise left no usable map (A8c1).
- **Start/stop:** VMT was started, canceled, restarted and canceled again in flight. No
  image was processed while stopped, and the published estimates stayed identical. The
  six existing tracks continued after the restart and six more were added.
- **Dropped images:** the A7c flight lost 23 images to timeouts during three stalls of
  0.2–0.8 s. The cause was not established. Tracking was not affected. A later flight of
  the same code in its default configuration (ideal navigation) dropped none.

Confirmed status does not guarantee a given accuracy. In the noisy flight, six markers
were 0.17–0.38 m off when first Confirmed.

Detailed reports are local and not in Git: `docs/evidence/vmt-impl-a8b5b1/`,
`vmt-impl-a8c1/`, `vmt-impl-a8c2/`, `vmt-impl-a7c/`.

## Known limitations

- One trajectory, one simulated camera and static markers.
- Reported covariance is too small: with noise, about 5% of errors fell inside the
  nominal 95% region (31% with ideal navigation).
- The compensation setting costs accuracy when navigation is better than stated.
- Vertical compensation is unit tested only.
- Confirmed tracks cannot recover, and a persistent false decode could be Confirmed.
- Confirmation and expiration thresholds are provisional.

## Outside this milestone

Possible later work, not a required plan:

- UAV Accelerator integration and its mission-facing detection contract
- Real camera and physical UAV validation
- Dynamic marker motion models
- Full navigation covariance propagation
- Navigation bias and drift compensation; time-correlated uncertainty
- Statistically calibrated covariance
- Confirmed-track recovery
- Additional false-positive filtering

## Reproduction

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select interfaces vmt webot_package && source install/setup.bash
colcon test --packages-select vmt && colcon test-result --test-result-base build/vmt

./launch/stacks/webots_vmt_benchmark.sh                                  # ideal
./launch/stacks/webots_vmt_benchmark.sh --sensors slam-sensors-vmt-nav-xy50 \
  --vmt-overlay src/vmt/config/vmt_noisy_nav_overlay.yaml                # noisy
./launch/stacks/webots_vmt_benchmark.sh \
  --vmt-overlay src/vmt/config/vmt_action_control_overlay.yaml           # start/stop
```

These repeat the flights. The scripts that recorded and scored them are in the local
evidence directories.
