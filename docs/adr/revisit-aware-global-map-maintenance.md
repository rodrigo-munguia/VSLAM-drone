# ADR — Revisit-Aware Global Map Maintenance

**Status:** Accepted architectural direction  
**Scope:** GlobalSLAM  
**Project:** VSLAM-drone  
**Revisions:** GSLAM-MAP-ARCH-ADR-A2 — revisit awareness, evidence lifecycle, preventive vs deferred maintenance

## 1. Context

GlobalSLAM is responsible for constructing, maintaining and refining a persistent representation of the environment observed by the drone.

During exploration, the system must extend the Global map to represent previously unmapped regions. During revisiting, however, the system already possesses information about the observed environment and should preferentially reuse, consolidate and improve that information.

Continuously introducing new keyframes and landmarks without considering existing map information can lead to unnecessary map growth, redundant representations, increased computational workload and reduced long-term scalability.

Furthermore, revisiting an already mapped region does not necessarily imply that a significant global trajectory correction is required.

GlobalSLAM must therefore distinguish between the need to correct accumulated estimation drift, the opportunity to improve existing map information, and the need to extend the map.

Revisit awareness—recognizing that current observations overlap historically mapped structure—shall not be equated with authorization to perform a full global correction. The architecture must treat **historical geographic or appearance overlap** and **estimated global pose reliability** as distinct concerns: overlap indicates that complementary access to historical map information may be worthwhile; pose reliability and correction benefit determine whether a substantial graph correction is justified.

Maintenance actions that improve the map without waiting for correction authorization should remain architecturally available, subject to the same evidence and safety invariants as corrective operations.

This ADR establishes the desired architectural behavior independently of the specific algorithms, data structures, thresholds or optimization techniques used to implement it.

## 2. Architectural decision

GlobalSLAM shall evolve toward a persistent, revisit-aware and continuously maintained Global map.

The central design principle is:

**The Global map should grow primarily when the drone explores new areas, and improve primarily when the drone revisits known areas.**

Growth in the persistent landmark and keyframe populations should be justified by additional useful information rather than by mission duration, distance traveled or the number of incoming LocalSLAM keyframes alone.

GlobalSLAM shall balance the following complementary objectives:

- Global trajectory consistency.
- Reuse of previously mapped information.
- Continuous map refinement.
- Consistent landmark identity.
- Controlled landmark and keyframe density.
- Long-term map quality.
- Computational efficiency and scalability.
- Complementary access to historical map information during both exploration and revisiting.
- Separation of evidence discovery from authoritative persistent map modification.

## 3. Revisit awareness, evidence, and maintenance timing

### Revisit awareness independent of global correction

GlobalSLAM should maintain revisit awareness whenever incoming observations plausibly overlap previously mapped regions, whether or not a full graph correction is authorized, scheduled or likely.

Revisit awareness enables complementary use of historical landmarks, keyframes, connectivity and geometric context. It does not, by itself, mandate correction, consolidation commits, fusion, pruning or permanent keyframe growth.

### Historical overlap versus pose reliability

The architecture shall distinguish:

- **Historical overlap:** evidence that current observations relate to structure already represented in the Global map (e.g. correspondences, visibility, spatial or topological relatedness). This supports reuse, consolidation opportunities and maintenance reassessment.
- **Estimated pose reliability and correction benefit:** evidence that accumulated Global pose error is significant enough that a full graph correction is expected to yield meaningful trajectory or map benefit.

High overlap with weak or absent correction evidence should favor **improvement-oriented** maintenance (reuse, consolidation, quality assessment, growth restraint) rather than automatic graph correction. Substantial pose error with reliable correction evidence may justify **corrective** maintenance including full graph optimization, followed by reconciliation of affected map information.

Neither condition alone shall be treated as a sufficient substitute for the other.

### Complementary access to historical map information

Historical map information should remain accessible for:

- Association and observation proposals.
- Geometric refinement and consolidation planning.
- Identity reconciliation and quality assessment.
- Re-evaluation of prior landmark initialization and keyframe retention decisions.

Such access is complementary to the ordinary temporal mapping window: it enables revisit-conditioned decisions without requiring every historical element to participate in every optimization.

### Evidence discovery versus authoritative modification

The architecture should permit **discovery and evaluation** of revisit-related evidence (observations, correspondences, support populations, feasibility assessments) to proceed independently of **authoritative persistent modification** of the Global map.

Discovery may occur on snapshots, staged workspaces or non-authoritative views, provided provenance and invalidation contracts remain explicit. Commits to the persistent map remain governed by defined ownership, transaction and synchronization rules (see architectural invariants).

Delayed or batched evidence remains valid only within its **temporal validity** context: generation, correction epoch, map sequence and invalidation policies must prevent stale discovery results from authorizing unsafe mutations. The specific validity rules are implementation matters; the architectural requirement is that delayed evidence cannot silently outlive the map state it was evaluated against.

### Immediate preventive versus deferred corrective maintenance

**Immediate preventive maintenance** addresses revisit conditions early to limit unnecessary growth and preserve consistency before errors compound. Illustrative goals (not mandatory synchronous steps):

- Prefer reuse over redundant landmark birth when reliable historical association exists.
- Defer or suppress persistent growth when overlap indicates sufficient coverage.
- Re-assess weak, redundant or duplicated representations when new observations arrive.
- Withhold irreversible actions when identity or geometry remains uncertain.

**Deferred corrective maintenance** addresses accumulated drift or inconsistency once reliable evidence justifies a stronger intervention. Illustrative goals:

- Full graph correction when correction benefit is demonstrated.
- Post-correction exploitation of improved geometry to strengthen historical observations, consolidate identities and reconcile previously admitted keyframes and landmarks.
- Consolidation or refinement that was unsafe or low-utility before correction but becomes appropriate afterward.

Preventive and corrective maintenance are complementary. Neither category shall be defined solely by whether a full graph correction occurred.

### Reconsideration of prior decisions

Previously initialized landmarks and admitted keyframes should remain subject to **reconsideration** when new revisit evidence arrives: a past birth or admission decision need not be treated as permanently correct.

Reconsideration may strengthen, merge, prune, replace or decline to retain persistent entities. Uncertain cases should remain deferred rather than irreversibly committed.

Following a successful global correction, the architecture should allow exploitation of **improved global geometry** together with **historical overlap** to refresh associations, refine landmarks and keyframes, and complete maintenance that depends on consistent large-scale structure.

This ADR does not prescribe a revisit state machine, a particular inter-component interface, mandatory synchronous ordering, or specific algorithms for projection, matching, BA, fusion, pruning or admission.

## 4. Significant accumulated drift correction

GlobalSLAM shall provide a mechanism for correcting significant accumulated estimation drift when the drone revisits a previously mapped region.

Full graph optimization should preferably be used when reliable revisit evidence indicates that a substantial correction is required across the Global trajectory or map.

Such corrections are expected to be particularly valuable after extended exploration trajectories, although trajectory length alone shall not determine whether a full graph correction is necessary.

The decision to perform a full graph correction should consider the reliability, significance and expected benefit of the available correction evidence.

The system should prefer fewer meaningful full graph corrections over frequent corrections of uncertain or negligible utility.

Subsequent full graph corrections shall remain possible whenever justified by reliable evidence, including after an earlier successful correction.

## 5. Independent map consolidation

Revisiting a previously mapped region shall be considered an opportunity to improve the Global map, regardless of whether a full graph correction is required.

When accumulated drift is relatively small, or when the available evidence does not justify full graph optimization, reliable historical observations should still be exploited.

GlobalSLAM should be capable of incorporating relevant historical and current observations into a common geometric refinement process, including the participation of historical and recent keyframes in Bundle Adjustment where appropriate.

This provides a mechanism for improving cross-temporal map consistency and effectively closing loops through observation-based optimization without requiring full pose-graph optimization.

Map consolidation shall not be unnecessarily dependent on the successful execution of a full graph correction.

The absence of sufficient evidence for a global correction shall not, by itself, invalidate otherwise reliable historical observations.

Conversely, failure to authorize a full graph correction shall not automatically imply that consolidation is safe or beneficial.

Consolidation must have appropriate evidence of observation validity, geometric compatibility and expected mapping utility.

## 6. Historical landmark reuse

GlobalSLAM should preferentially associate current observations with existing landmarks whenever reliable correspondence evidence is available.

During revisiting, previously mapped landmarks should be considered reusable map information rather than being unnecessarily replaced by newly initialized landmarks.

Historical landmark reuse should support:

- Current pose refinement.
- Additional observations of existing landmarks.
- Improved landmark geometry.
- Cross-temporal map connectivity.
- Map consolidation.
- Long-term landmark quality assessment.

Historical information should remain available for future observations even when it is outside the current temporal mapping window.

## 7. Continuous landmark identity consolidation

The Global map should aim to maintain a single logical landmark representation for each reliably identifiable physical landmark.

When sufficient evidence establishes that two or more map landmarks represent the same physical feature, the system should reconcile their identities and compatible observation histories.

Landmark fusion shall be considered a continuous map maintenance capability rather than an operation exclusively associated with full graph loop closure.

Fusion opportunities may arise during:

- Full graph correction.
- Independent map consolidation.
- Historical landmark reuse.
- Ordinary mapping.

Fusion should preserve valid observations, geometric consistency, stable identity semantics and map integrity.

The system shall avoid irreversible fusion when physical landmark identity remains uncertain.

Temporary duplication is preferable to an incorrect association that compromises map consistency.

## 8. Controlled landmark initialization and density

GlobalSLAM should initialize new landmarks primarily when they provide useful additional information.

The existence of unmatched image features shall not, by itself, imply that new landmarks are required.

During revisiting, the system should preferentially:

1. Reuse reliable existing landmarks.
2. Reconcile duplicated landmark representations.
3. Identify weak or redundant map information.
4. Evaluate the remaining useful landmark coverage.
5. Initialize new landmarks where additional information is needed.

These are logical priorities rather than a mandatory synchronous execution sequence.

GlobalSLAM should aim to maintain an appropriate density and spatial distribution of reliable landmarks.

Density management should balance:

- Sufficient observable features for pose estimation.
- Adequate spatial coverage.
- Geometric observability.
- Landmark quality.
- Map compactness.
- Computational workload.

The desired landmark population may vary with environmental characteristics and observation conditions.

The objective is not to impose a universally fixed landmark count, but to avoid unnecessary growth while preserving mapping and estimation quality.

## 9. Landmark quality maintenance

The Global map should support the continuous assessment and maintenance of landmark quality.

Previously initialized landmarks may become unreliable, redundant, poorly constrained or insufficiently useful for future observations.

During revisiting, GlobalSLAM should use newly available evidence to identify opportunities to:

- Strengthen reliable landmarks through additional observations.
- Refine uncertain landmark geometry.
- Fuse duplicate representations.
- Remove persistently weak or redundant landmarks.
- Replace unsuitable landmarks where necessary.

A landmark shall not be considered weak solely because it was not detected during an individual revisit.

Landmark quality assessment should account for whether a meaningful observation opportunity actually existed.

Pruning and replacement should preserve sufficient map coverage, geometric observability and historical connectivity.

Map maintenance should favor the retention of useful information rather than simply maximizing or minimizing the number of landmarks.

## 10. Independent Global keyframe admission

LocalSLAM and GlobalSLAM have different estimation and mapping responsibilities.

LocalSLAM shall remain free to select and propose keyframes according to its own estimation requirements.

GlobalSLAM should not necessarily retain every incoming LocalSLAM keyframe as a permanent member of the Global map.

Instead, GlobalSLAM should be capable of determining whether an incoming keyframe provides sufficient additional information to justify permanent retention.

Potential reasons for retaining a keyframe include:

- Extension of mapped coverage.
- Useful viewpoint diversity.
- Improved geometric observability.
- Additional reliable landmark observations.
- Strengthened map connectivity.
- Support for global correction or map consolidation.
- Improved representation of an existing region.

During revisiting, incoming keyframes that provide limited additional long-term information should not necessarily increase the persistent Global keyframe population.

The decision to retain a keyframe should consider its mapping contribution rather than relying exclusively on temporal or spatial separation.

## 11. Keyframe processing versus permanent retention

The usefulness of an incoming keyframe shall not be determined exclusively by whether it is permanently retained in the Global map.

An incoming keyframe may provide useful information for:

- Revisit detection.
- Global correction estimation.
- Correction consensus.
- Historical landmark observations.
- Pose refinement.
- Map consolidation.
- Landmark fusion and quality assessment.

The architecture should therefore permit a distinction between processing incoming keyframe information and permanently retaining that information as a Global keyframe.

Any such distinction must preserve the mathematical validity of retained constraints, observation ownership, stable identity semantics and correction provenance.

Selective keyframe admission shall not unnecessarily reduce the evidence available for reliable loop closure or map consolidation.

The specific mechanisms for temporary keyframe processing, permanent admission, historical keyframe replacement, pruning or information preservation are intentionally left open for future investigation.

## 12. Integrated revisit behavior

When the drone revisits a previously mapped region, GlobalSLAM should evaluate the available information according to three principal objectives (see also §3 for preventive versus deferred maintenance and evidence separation).

### Significant global correction

When reliable evidence indicates substantial accumulated drift, perform an appropriate global correction and subsequently reconcile the affected map information—typically **deferred corrective** maintenance once correction benefit is established (§3).

### Map consolidation

When full graph correction is not required or justified, exploit reliable historical and current observations to improve map consistency, landmark quality and pose estimation. This may include **immediate preventive** or **deferred corrective** consolidation depending on evidence strength and geometric validity.

### Ordinary map maintenance

When neither global correction nor additional consolidation is justified, continue ordinary mapping while applying **preventive** restraint: reuse historical information, reconsider prior births and admissions, and avoid unnecessary persistent map growth.

These objectives are complementary rather than mutually exclusive architectural capabilities. Revisit awareness (§3) may be active even when none of the three objectives authorizes a graph transaction.

A single revisit may provide opportunities for global correction, consolidation, landmark fusion, quality assessment and selective initialization.

The specific routing, scheduling and transaction mechanisms shall be determined through subsequent technical investigations.

## 13. Desired behavior during an ideal revisit

Consider a drone revisiting an already well-mapped region under comparable observation conditions, with negligible accumulated drift and sufficient reliable historical landmarks.

The desired behavior is:

- LocalSLAM continues its normal estimation process.
- Incoming visual information is processed by GlobalSLAM.
- Existing landmarks are successfully reused.
- Additional useful observations strengthen the existing map.
- Relevant camera poses and landmark geometry are refined where beneficial.
- No unnecessary full graph correction is performed.
- No duplicate logical landmarks are introduced.
- No new landmarks are initialized when existing coverage is sufficient.
- No redundant permanent keyframes are retained without useful additional information.
- Existing reliable map information is preserved.

Under repeated equivalent revisits, the persistent map should tend toward a stable landmark and keyframe population while continuing to improve its geometric quality.

This is an architectural target rather than an unconditional requirement for every individual revisit.

## 14. Architectural invariants

Future implementations should preserve the following invariants.

### Estimation independence

Global map maintenance shall not unnecessarily interfere with the continuous estimation responsibilities of LocalSLAM.

### Information-driven growth

Persistent map growth should be justified by useful additional information.

### Observation consistency

Map observations shall maintain valid associations with their corresponding landmarks and camera poses.

### Identity consistency

Landmark and keyframe identity management shall preserve the integrity of all dependent map information.

### Geometric consistency

Map maintenance operations shall preserve or improve geometric consistency and shall avoid introducing unsupported deformation.

### Correction reliability

Global correction decisions shall prioritize reliable and meaningful corrections over correction frequency.

### Safe maintenance

Uncertain fusion, pruning, replacement or correction operations should be deferred rather than committed without sufficient evidence.

### Computational scalability

Mapping, optimization and maintenance workloads should remain manageable as the mission duration and mapped environment increase.

### Explicit authority

Persistent Global map modifications shall follow clearly defined ownership, synchronization and transaction contracts.

### Evidence–mutation separation

Revisit and maintenance evidence may be discovered, scored and staged without immediately mutating the authoritative map; commits require explicit authorization and valid temporal provenance (§3).

### Configurability

The architecture should permit appropriate configuration for different environments, sensors and operational requirements without requiring unnecessary algorithmic complexity.

## 15. Evaluation principles

Future development should be evaluated using complementary measures rather than a single trajectory error or loop-closure count.

Relevant evaluation dimensions include:

- Global and Local trajectory accuracy.
- Significant drift recovery.
- Reliability and utility of committed corrections.
- Historical landmark reuse.
- Cross-temporal observation connectivity.
- Landmark geometric quality.
- Duplicate landmark population.
- Landmark birth, fusion and removal rates.
- Persistent landmark density.
- Incoming versus permanently retained keyframes.
- Persistent keyframe redundancy.
- Map growth during exploration and revisiting.
- Bundle Adjustment effectiveness.
- Map integrity.
- Computational cost and memory consumption.

Repeated-revisit experiments should explicitly evaluate whether the map continues to grow unnecessarily when observing an already sufficiently mapped region.

A desirable long-term outcome is a map that remains compact and computationally manageable while improving through repeated observations.

## 16. Implementation philosophy

This ADR intentionally does not prescribe specific:

- Feature descriptors.
- Matching algorithms.
- Pose estimation or revisit **detection** algorithms.
- An explicit revisit **state machine**.
- Inter-component **communication interfaces** (e.g. between mapping workers).
- Mandatory **synchronous** processing order across discovery and commit.
- Particular landmark **projection** or **matching** implementations.
- Consensus formulations.
- Correction significance metrics.
- Graph optimization methods.
- Bundle Adjustment formulations.
- Landmark fusion algorithms.
- Landmark quality metrics.
- Density thresholds.
- Keyframe admission policies.
- Pruning policies.
- Marginalization techniques.
- Scheduling strategies.
- Numerical thresholds.
- Data structures.

These mechanisms may evolve independently as new experimental evidence becomes available.

Implementation should proceed incrementally, favoring simple, robust and experimentally justified solutions.

Existing validated capabilities should be reused where appropriate.

New mechanisms should be introduced to address demonstrated limitations or clearly established architectural requirements.

Complexity should not be introduced solely to achieve theoretical generality without practical benefit.

## 17. Consequences

### Expected benefits

- More reliable reuse of previously mapped environments.
- Reduced unnecessary full graph optimization.
- Improved cross-temporal map consistency.
- Reduced duplicate landmark populations.
- Controlled persistent map growth.
- Improved long-term landmark quality.
- More efficient keyframe retention.
- Reduced computational and memory growth during repeated missions.
- Improved scalability for long-duration operation.

### Architectural challenges

- Distinguishing useful historical observations from unreliable associations.
- Determining when global correction is necessary.
- Maintaining geometric consistency during independent consolidation.
- Preserving identity and observation ownership during fusion and pruning.
- Balancing map compactness against geometric observability.
- Preserving useful information when incoming keyframes are not permanently retained.
- Maintaining bounded computational workload.
- Coordinating maintenance operations with ongoing mapping and estimation.

These challenges shall be addressed through subsequent focused investigations and implementation decisions.

## 18. Evolution of this ADR

This ADR establishes the intended architectural direction for GlobalSLAM.

It is not a declaration that all described capabilities are currently implemented.

**GSLAM-MAP-ARCH-ADR-A2** integrated revisit awareness independent of correction authorization, overlap versus pose reliability, preventive versus deferred maintenance, reconsideration of prior landmark and keyframe decisions, post-correction exploitation of improved geometry, temporal validity of delayed evidence, and separation of evidence discovery from authoritative modification—without prescribing implementation techniques.

Subsequent implementation plans and technical ADRs should reference this document and explain how their proposed mechanisms contribute to its objectives.

Specific techniques may be replaced, extended or removed without modifying this ADR, provided that the architectural objectives and invariants remain unchanged.

If future experimental evidence demonstrates that an architectural objective or invariant should change, this ADR should be explicitly revised or superseded, with the rationale documented.

## 19. Central architectural principle

**Explore to extend the map. Revisit to improve the map. Correct significant drift when justified. Reuse reliable information. Consolidate duplicated information. Replace weak information. Retain only the additional information that provides meaningful mapping value.**