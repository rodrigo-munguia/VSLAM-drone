# ADR-ATP-001 — Modular Aerial Target Perception Architecture

**Project:** VSLAM-drone (EKF-MonoSLAM-Range-To-Base)  
**Date:** 2026-12-16  
**Status:** Accepted — initial architecture  
**Scope:** High-level architecture and module responsibilities

## 1. Context and motivation

The UAV-accelerator project is investigating cooperative robotic applications involving an aerial robot and a ground robot.

One candidate demonstration consists of an aerial robot detecting, tracking and spatially localizing a moving ground target using a downward-facing monocular camera. The estimated target state can be used to improve aerial following behavior and provide spatial information to a cooperating ground robot.

The initial scenario assumes that the aerial robot has access to an external navigation solution, such as GPS-aided flight-controller position and attitude estimates. Future scenarios may use SLAM-based localization instead.

VSLAM-drone already provides visual feature processing, camera geometry, range-assisted landmark initialization, landmark estimation, mapping and simulation capabilities that may be reused for this development.

However, the new functionality shall not be implemented as a demonstration-specific extension of the existing SLAM estimators. It shall be developed as a collection of independent, reusable perception modules.

## 2. Architectural objectives

The architecture shall:

- Support image-based target tracking independently of metric target localization.
- Support static environmental mapping using externally supplied navigation poses.
- Prevent potentially dynamic image regions from contaminating the static map.
- Estimate the spatial state of a ground target using visual observations and reconstructed environmental geometry.
- Support temporal target-state prediction during temporary visual occlusions.
- Provide perception outputs suitable for aerial control and cooperative robotic applications.
- Allow individual modules to be developed, executed, validated and improved independently.
- Reuse existing VSLAM-drone algorithms where appropriate.
- Preserve existing LocalSLAM and GlobalSLAM functionality.
- Support standalone simulation, recorded-data replay and eventual embedded deployment.

## 3. Architectural decision

The new subsystem shall initially consist of three independent logical perception modules:

1. Visual Detection and Tracking (VDT).
2. Navigation-Aided Mapper (NAM).
3. Spatial Target Estimator (STE).

The provisional collective name for these capabilities is Aerial Target Perception (ATP).

The modules shall communicate through explicit data interfaces rather than accessing each other's internal estimator states.

Logical module independence does not prescribe a particular ROS 2 package, process, node or threading architecture.

### 3.1 Visual Detection and Tracking (VDT)

**Purpose**

Detect and track objects of interest in the image domain.

**Responsibilities**

- Detect candidate targets.
- Maintain target identity across successive observations.
- Estimate target image-space position and extent.
- Generate image exclusion masks for potentially dynamic regions.
- Provide tracking confidence and validity information.
- Support target reacquisition.

**Conceptual inputs**

- Camera images.
- Detection and tracking configuration.
- Optional target-selection information.

**Conceptual outputs**

- Timestamped 2D target observations.
- Target identifiers and tracking status.
- Image exclusion masks associated with their corresponding camera frames.

Target observations and mapping exclusion masks shall be logically distinct outputs.

The module shall remain independent of environmental mapping, terrain estimation, drone localization and spatial target estimation.

The initial detector and tracker may use simple visual techniques suitable for controlled experimentation. Future implementations may incorporate neural-network-based detection, segmentation and multi-object tracking without requiring changes to the other modules.

### 3.2 Navigation-Aided Mapper (NAM)

**Purpose**

Estimate the spatial structure of a static environment using externally supplied camera poses and visual observations, optionally aided by range measurements.

**Responsibilities**

- Detect and associate static visual features.
- Initialize metric landmarks when sufficient information is available.
- Refine landmark estimates using subsequent observations.
- Maintain landmark quality and uncertainty information.
- Manage the lifecycle of the map and its landmarks.
- Respect optional image exclusion masks.

**Conceptual inputs**

- Camera images and calibration.
- Externally supplied navigation poses.
- Sensor extrinsic calibration.
- Optional range measurements.
- Optional image exclusion masks.

**Conceptual outputs**

- Estimated 3D environmental landmarks.
- Landmark uncertainty and quality information.
- Map reference frame and temporal information.
- Mapping validity and diagnostic information.

NAM shall be implemented as an independent mapping module, not as an operating mode of LocalSLAM or GlobalSLAM.

It shall own its estimator state, configuration, map-management policy and execution lifecycle.

NAM shall not be responsible for estimating or correcting the aerial robot's navigation pose.

The mapper shall be target-agnostic. Exclusion masks shall represent generic image regions that must not contribute to static mapping, regardless of their semantic content.

When supplied, exclusion masks shall be considered during feature detection, landmark initialization, observation association and landmark refinement.

Temporary exclusion or occlusion of an existing static landmark shall not, by itself, imply that the landmark must be removed.

The mapper shall support standalone operation without VDT or STE.

Existing VSLAM-drone algorithms may be reused directly or selectively extracted into shared components. A comprehensive refactoring of existing SLAM estimators is not a prerequisite for NAM development.

### 3.3 Spatial Target Estimator (STE)

**Purpose**

Estimate and maintain the spatial state of a target using image-space observations, environmental landmarks and camera poses.

**Responsibilities**

- Identify environmental landmarks relevant to target localization.
- Infer the local terrain geometry supporting the target.
- Generate metric target observations from image-space measurements and estimated terrain geometry.
- Estimate target position, velocity and uncertainty over time.
- Predict target motion during bounded periods of visual occlusion.
- Manage spatial tracking validity and reacquisition.

**Conceptual inputs**

- Timestamped 2D target observations.
- Estimated environmental landmarks and associated quality information.
- Camera calibration.
- Externally supplied camera poses.

**Conceptual outputs**

- Estimated target position.
- Estimated target velocity.
- Target-state uncertainty.
- Spatial tracking status and validity.
- Optional terrain-estimation diagnostics.

Terrain inference and spatial target estimation shall initially belong to the same logical module.

Internally, the implementation should preserve distinguishable responsibilities for terrain inference, metric observation generation and temporal target estimation.

Terrain inference may be extracted into an independent module in the future if its complexity or reuse requirements justify that decision.

Dynamic target states shall be maintained independently of the static environmental map.

## 4. Data flow

The principal information flow is:

- Camera images are supplied to VDT and NAM.
- Navigation poses are supplied to NAM and STE.
- Available range measurements are supplied to NAM.
- VDT supplies image exclusion masks to NAM.
- VDT supplies 2D target observations to STE and external control consumers.
- NAM supplies environmental landmarks to STE.
- STE supplies spatial target states to external control and cooperative robotic consumers.

VDT shall not depend on NAM or STE.

NAM shall not depend on STE and shall support operation without VDT.

STE shall consume explicit outputs from the other modules without accessing their internal estimator states.

No mandatory feedback from STE into NAM is introduced by this initial architecture.

## 5. Navigation and reference frames

The initial implementation assumes that navigation position and attitude are externally available, with potentially non-negligible measurement errors.

The architecture shall not depend on GPS as a specific localization technology.

Future navigation providers may include LocalSLAM, other visual localization systems or alternative navigation estimators.

Camera observations, navigation poses, range measurements, landmarks and target states shall have unambiguous temporal and spatial reference semantics.

Cooperative target localization shall require a known transformation between the target-estimation reference frame and the reference frame used by the cooperating robot.

The specific pose-provider interfaces, coordinate-frame conventions and uncertainty representations shall be defined during subsequent technical design.

## 6. Execution and timing

The architecture shall not require all three modules to execute at the same frequency.

Modules may operate asynchronously, subject to explicit temporal association and data-validity requirements.

In particular:

- Exclusion masks shall correspond to the images being processed.
- Camera poses shall correspond to image acquisition times.
- Target observations shall retain their original measurement timestamps.
- Spatial target outputs shall distinguish observed estimates from predicted estimates.
- Stale or invalid information shall not silently be treated as a current valid measurement.

The specific synchronization, buffering and missing-data policies are deferred to technical design.

## 7. Control and cooperative orchestration boundaries

The perception subsystem shall provide information to external control and orchestration components.

It shall not directly own:

- Flight-control loops.
- Drone trajectory generation.
- Ground-robot navigation.
- Multi-robot mission orchestration.
- Robot-level operational safety policies.

Image-space target observations shall be available independently of spatial target-estimation convergence.

External controllers may initially use image-based following and subsequently incorporate spatial target position and velocity when reliable estimates become available.

The cooperating ground robot may consume the spatial target state through a shared or transformable reference frame.

## 8. Initial demonstration scope

The initial development shall target a controlled demonstration involving:

- A multirotor aerial robot.
- A downward-facing monocular camera.
- An externally supplied navigation solution.
- A single moving ground target.
- Optional downward-facing range measurements.
- Locally planar terrain as an initial terrain model.
- Image-based target tracking.
- Static mapping with dynamic-region exclusion.
- Metric target localization and temporal tracking.
- Spatial target-state sharing with external consumers.

The architecture shall not unnecessarily restrict future support for multiple targets, more complex terrain, alternative camera configurations or SLAM-based navigation.

The exact client demonstration scenario remains subject to clarification.

## 9. Known technical challenges

Subsequent technical design and validation shall consider:

- Navigation-pose uncertainty and its effect on landmark reconstruction.
- Correlations induced by shared navigation errors.
- Metric landmark initialization and observability.
- Dynamic-object contamination of visual observations.
- Range measurements potentially returning from a moving target rather than the ground.
- Distinguishing ground-supporting landmarks from other static structures.
- Defining a meaningful target reference point for ground-based localization.
- Propagating terrain and navigation uncertainty into spatial target estimates.
- Target-state prediction and validity during occlusion.
- Computational efficiency and bounded resource consumption.
- Reference-frame registration between cooperating robots.

These challenges do not prescribe specific estimation algorithms at the architectural level.

## 10. Deferred technical decisions

The following decisions are intentionally deferred:

- NAM mathematical formulation and estimator architecture.
- Landmark state parameterization and uncertainty representation.
- Landmark initialization and refinement algorithms.
- Map representation, persistence and lifecycle.
- Specific feature detectors, descriptors and association algorithms.
- VDT detection and temporal tracking algorithms.
- Exclusion-mask representation and missing-mask policy.
- STE terrain-inference and target-motion models.
- Target-state dimensionality and filtering algorithms.
- ROS 2 package organization and message definitions.
- Process and threading architecture.
- Numerical accuracy, latency and computational requirements.

These decisions shall be addressed through focused module-level design, source-code investigation and experimental validation.

## 11. Development and validation strategy

Development shall proceed incrementally, beginning with NAM.

Each module shall be independently testable using synthetic observations, simulation ground truth or recorded sensor data as appropriate.

The initial development sequence is:

1. NAM technical design and focused investigation of reusable VSLAM-drone machinery.
2. Standalone NAM implementation and validation.
3. VDT technical design and initial implementation.
4. Dynamic-region exclusion validation.
5. STE technical design and implementation.
6. Integrated perception-pipeline validation.
7. Integration with external following and cooperative orchestration components.

The development sequence may be refined as technical dependencies become better understood.

## 12. Consequences

### Positive

- Independent evolution of mapping, visual tracking and spatial target estimation.
- Reduced risk of regressions in existing SLAM estimators.
- Reusable navigation-aided mapping capability.
- Support for alternative navigation and visual detection technologies.
- Incremental validation and integration.
- Potential reuse beyond the initial cooperative robotics demonstration.

### Trade-offs

- Explicit inter-module interfaces and temporal association are required.
- Independent estimators may not preserve all statistical cross-correlations.
- Selective extraction of existing algorithms may require limited refactoring.
- Terrain estimation remains coupled to target localization at the logical-module level until future requirements justify separation.

## 13. Architectural conclusion

VSLAM-drone shall be extended with three independent perception modules: Visual Detection and Tracking, Navigation-Aided Mapper and Spatial Target Estimator.

The first development effort shall focus on the independent Navigation-Aided Mapper, preserving the existing SLAM estimators and reusing their underlying algorithms where technically appropriate.

The architecture prioritizes modularity, incremental development, experimental validation and reuse beyond the initial demonstration.
