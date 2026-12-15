# FW-A6b.0 · Plot2 compatibility and fixed-wing cruise smoke

The common payload's standard ROS Image now appears in Plot2 alongside the existing trajectory and local-map views. LocalSLAM optionally exports matched image points with the source image's acquisition timestamp. Plot2 uses those stamps to display actual tracked points on the corresponding frames. The calm fixed-wing experiment established the requested cruise altitude and speed before estimator enable.

## Interface audit and implementation

| Display | Source and coordinate convention | Plot2 path |
|---|---|---|
| Camera, legacy | `Frame_topic`, `interfaces/Frame`, embedded Image converted to BGR8 | Default `Image_input=legacy`, `Frame_callback` and `draw_frame_window` |
| Camera, standard | `~/image`, remapped to `/payload/image` carrying the original optical frame, RGB8 and acquisition stamp | `Image_input=standard`, cv_bridge BGR8 conversion and the existing image pane |
| Features, legacy | `lslam_data_topic`, `interfaces/Lslam`, measured matched pixels and unmatched predictions, without an image stamp | Existing legacy overlay uses its original latest-result behavior |
| Features, standard | `/lslam/image_tracks`, optional PolygonStamped diagnostic, image stamp copied from the processed FRAME | Bounded pairing by exact stamp, and by optical frame when declared. Point x/y are native pixel coordinates and z distinguishes matched feature from matched anchor. |
| Estimated pose and path | Relative `odometry` and `path` remapped to LocalSLAM's public odom topics, XYZ up | Existing pose, XY, XZ and ZY plots |
| Ground truth | PointStamped on `GT_topic`, remapped from the A6a epoch-registered payload AHRS origin | Existing registered GT path. No second origin subtraction. |
| Local map | PointCloud2 on `landmarks`, public odom coordinates | Existing landmark distribution in the trajectory views |
| Position difference | Latest estimate and latest ground-truth point | Existing approximate, non-time-matched display. Numerical assessment separately interpolates registered truth at odometry stamps. |

The existing Lslam message lacked a camera stamp. The optional publisher reads the same measured matched-feature and matched-anchor outputs at visual publication and copies the exact processed image timestamp captured in `Visual_update_e`. The standard overlay omits unmatched predictions. Nothing in the algorithm reads the new diagnostic. Plot2 keeps up to 64 images and 64 track messages so either topic can arrive first. It shows the newest matching pair up to 0.5 s behind the latest received image. Without a current pair it shows the newest image without points. The rendering applies only display scaling and uses the same scale for raster and pixel positions. The legacy subscriptions and overlay are the default. Plot2 also joins its actual rendering thread on shutdown, replacing the join on an unused thread member.

## Cruise clearance and preparation

The mission followed ENU x = 3 m from y = −395 to +395 m at z = 80 m. The existing 1 km textured Earth environment covered the full segment. The fixed-wing engine used its airborne entry and flew straight, with both airspeed and ground speed measured at 15.0 m/s. The rigid payload and native acquisition remained at 400 × 240, 31.25 Hz camera, 125 Hz AHRS and 25 Hz laser. The captured mission ended at 52.672 s.

Bounding each committed pose by the minimum and maximum of the four surrounding terrain collision grid vertices gave **64.269–64.919 m aircraft AGL** and **63.690–64.340 m AHRS AGL** over the entire capture. These bounds concern local terrain under each origin. The model did not infer AGL from world Z or range. Native laser slant was 60.91–64.40 m, which also includes the effect of the off-nadir look direction and intervening terrain objects. The ground grid has 10 m spacing and the route stayed inside it.

Before scheduled enable at 3.000 s the capture recorded 93 valid camera frames, 374 valid AHRS samples and 74 valid lasers. The separate estimator replay enabled at that boundary with the historical B4 range configuration and the A6a historical attitude initialization. It used the existing velocity-free settings, no auxiliary aiding with GlobalSLAM disabled. The simulator recording was collected as soon as the terrain and route had been selected. The cruise estimator replay followed verification on the prior short fixed-wing bag.

## Image motion

Using `fx × (ground speed / camera frequency) / AGL` gives a translational approximation of 1.49–1.51 px per frame for the actual cruise height, 1.92 px at exactly 50 m and approximately 3.3 px at the 29 m range scale of the prior low-altitude fixed-wing experiment. This is a pinhole approximation, with no rotational or depth-variation term. The exposed tracked pixels have no persistent feature correspondence IDs in these visualization messages. Measured feature displacements were therefore not inferred from adjacent overlays.

## Files and reproduction

See the [interactive guide](GUIDE.md). The persistent `.fw-a6b0-data/` directory stores the MCAP bag, native JSONL and PNGs, source manifest, per-run component and observer logs and visual profiling CSVs. The previous `.fw-a6a-data/` recordings were reused read-only. The data directory is excluded from Git.

This slice adds the cruise JSON, capture script, assessment script, validation results, screenshots, report and guide in this directory. It extends the A6a observer and replay scripts with an explicit standard-image mode. Production changes are in Plot2's component header and source, and LocalSLAM's EKF header, visual update source, and component header and source. LocalSLAM's changes concern image timestamp retention and diagnostic publication only.

## Estimator results and visual checks

**Outcome C.** Visualization passed on both platforms. The higher cruise reproduced an initial velocity deficit and persistent along-track position error. The experiment identifies a behavior to investigate in FW-A6b.1 after user visual review.

The cruise enable call and historical-attitude initialization both occurred at simulation stamp 3.000 s. The initializer had 126 AHRS observations covering 1.000 s in its selected window. The first published odometry used for evaluation was at 3.035 s, so the assessment includes the initial estimate. All 1,229 received track packets matched an independently received camera acquisition stamp. There were 1,228 accepted visual updates, up to 87 matched features and 16 matched anchors per diagnostic, up to 119 tracked features and 54 active anchors in the estimator profile, and up to 160 points in the published landmark cloud. The existing range-assisted configuration produced features with only the 60.91–64.40 m laser depth source available and altitude fallback disabled.

| Cruise metric | Value |
|---|---:|
| Evaluation window | 3.035–52.547 s |
| Timestamp-matched odometry samples | 1,538 |
| Ground-truth distance | 742.68 m |
| Estimated path distance | 725.38 m |
| Horizontal / vertical / 3D RMSE | 17.19 / 0.45 / 17.19 m |
| Endpoint error / normalized endpoint error | 17.88 m / 2.41% |
| Endpoint along-track / cross-track error | −17.87 / −0.08 m |
| Ground-truth mean payload speed | 15.00 m/s |
| First / final estimated forward body velocity | 0.00 / 15.00 m/s |

Estimated velocity magnitude first reached 14 m/s at simulation time 8.683 s. Estimated forward velocity had recovered by the end, while the along-track displacement deficit persisted. Neither position nor scale was fitted to the ground truth. Sampled along-track error versus time and body-frame velocity are recorded in the [validation summary](validation.json).

The shorter A6a fixed-wing replay paired 321/321 received track packets and displayed actual points, path and map. The A6a multirotor ran through the full bag in this slice and produced odometry through 104.115 s. All 2,036 received track packets had a matching received camera timestamp. A default-mode Plot2 instance also displayed a real recorded image delivered through the legacy Frame message. That focused legacy probe exercised image rendering and did not repeat a legacy flight. [Cruise screenshot](cruise-plot2.png) · [A6a fixed-wing screenshot](a6a-fixed-plot2.png) · [A6a multirotor screenshot](a6a-multirotor-plot2.png) · [Legacy Frame screenshot](legacy-plot2.png)

The build and replay exercised the new visualization code and its stamp matching against real image data. The Plot2 geometry suite, five LocalSLAM suites covering camera, attitude, range and message conversion, and 18 ROS payload and launcher tests passed. Plot2 capture was verified during bag replay for the cruise. The guide includes the combined live Webots command using the same launcher and observer paths. That combined new-cruise invocation was not separately executed.

FW-A6b.0 ends at visual review. The proposed FW-A6b.1 investigation is to account for the initial velocity shortfall and subsequent along-track deficit on this same cruise recording.
