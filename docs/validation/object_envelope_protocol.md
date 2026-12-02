# Object-envelope protocol v1

Frozen before the first T019 coverage run on 2 December 2026. The machine-readable protocol is `configs/object_coverage_v1.json`. Changes require a new version and a recorded exposure entry.

## Claim and decision

The research question is whether a region predicted from an observed object snapshot contains that object's future labelled planar body. The primary endpoint is joint containment at every supported 0.1 s sample through 2 s. Secondary endpoints use 0, 0.5, 1, 3, 4 and 6.4 s. Sampling leaves between-sample motion unverified. Contact and execution safety require E05 and E07.

Use a provisional research screening target of at most 1% encounter violations with a one-sided 95% upper confidence bound. This is an investigator-selected screening threshold, chosen to make systematic model failures visible. It has no deployment safety interpretation. A separately justified deployment target is unresolved. Acceptance additionally requires adequate representation and explicit applicability for every claimed manoeuvre and no unresolved systematic failure mechanism.

For independent Bernoulli encounters with zero failures the upper bound is `1 - 0.05^(1/n)`. At least 299 independent encounters are needed to bring it below 1%. Origins within a track and tracks within a clip remain dependent. Use clip clusters for descriptive bootstrap intervals and report all clip-level rates. These intervals are exploratory on five development clips. A confirmatory run needs drive grouping or independently established encounter separation. Where drive identity is absent, report independence as unknown and withhold a confirmatory confidence claim. Counting overlapping origins as independent trials is prohibited.

## Cohorts and exposure

The five clips in the development manifest have been used in T024–T028, regardless of the dataset's train/val/test labels. They remain development data. Reserve 20 additional eligible clips using metadata only, sorted by SHA256 of `T029-v1/<clip_id>`, excluding all development IDs. Eligibility requires valid clips and the `scene` feature preset. Save the pinned dataset revision and exact IDs before any outcome inspection. This is a disjoint exploratory evaluation cohort. Country, month, hour and platform metadata cannot establish different drives.

If a development run exposes structural failures, record a reject/revise decision before consuming the reserved cohort. Freeze any revision and its applicability before that evaluation. Additional manoeuvre-enriched clips are diagnostic data and must be labelled accordingly. Every run records split, input hashes, code, configuration, outcome exposure and any changes motivated by earlier runs.

## Observations and truth

Evaluate every 10 Hz origin in each scene, including short remaining windows. Primary populations are vehicles with `in_scene=true`, finite position, yaw, dimensions and velocity. Keep followers in primary coverage because responsibility exclusions cannot establish object prediction validity. Record the existing A2 follower flag separately. Option Y is disabled. All origin rows remain in accounting, including unobserved objects, missing velocity, invalid geometry and nonvehicle classes. VRU, static and unknown occupancy can be measured as secondary populations using their declared shapes.

The predictor consumes one snapshot. Backward-derived velocity is available at that snapshot. The existing scene positions and orientations come from offline pose reconstruction and interpolation of labels, which can use a later raw sighting. Consequently this experiment validates the supplied snapshot assumptions in label-assisted replay. It does not validate a live perception estimator. Future labels cannot affect the occupancy function given a fixed snapshot.

Truth consists of the future track's full oriented rectangle in the scene world frame. No missing labels are extrapolated. Primary truth support requires a present finite box, unchanged class and `gap_s == 0`. The scene suppresses ordinary gaps below 0.15 s, so even supported rows generally include ordinary label interpolation. Larger interpolated gaps are unavailable in the primary result and retained as a separate sensitivity. Missing ticks, gaps, class changes, track endings and clip endings are counted explicitly. Identity and ego-self-label flags remain diagnostic because labels cannot establish ground truth for those flags.

At each horizon report three outcomes. Any supported violation is a known failure even if other truth is missing. Complete supported windows with all bodies contained are successes. All remaining windows are unknown. Give the failure fraction among complete windows, the known failure count including incomplete windows, the unknown share and lower/upper failure fractions over all eligible origins. First exit is the first observed failing sample and the previous contiguous supported contained sample, with a wider origin-to-failure bracket when earlier truth is missing. A sampled exit bracket does not certify the continuous first exit.

## Frozen comparisons

Compare the T024 heading-line/RSS-inspired `foreseeable` and physical `turn` envelopes on identical snapshots. Their historical longitudinal and lateral bounds differ, so the experiment measures the full configured models. Save a third diagnostic turning variant with foreseeable longitudinal and VRU bounds to isolate the regime change. It uses the existing Bosetti lateral-acceleration function. Each variant includes the full effective parameters, version, object identities, time grid and a configuration hash.

Position uncertainty 0.3 m, scalar speed uncertainty 0.5 m/s and heading uncertainty 0.05 rad are assumptions. Keep the fixed heading line, zero initial lateral response speed, origin-started 2 s response and fixed vehicle dimensions visible. The lane-map sensitivity is a zero-heading-error proxy and supplies no lane geometry. No retrospective manoeuvre tag selects the prediction regime.

Use the existing 0.01 s integration and 0.1 s evaluation grid. Numerical containment tolerance is 1e-6 m. Report sensitivity to 0.1 m and 0.3 m added geometric allowance without changing the primary bound. Integration and angular-rate sampling errors remain a limitation of the prototype formulas. A later interval geometry implementation must address them before certified contact claims.

## Measurements and diagnosis

For every object/origin/model/offset save support status, containment, longitudinal and lateral excess, maximum corner excess, region area or an explicit upper bound, initial body failure and the effective configuration hash. Rectangle containment projects every corner onto both origin axes. For VRU/unknown bodies require every corner to lie in both disks, which exactly tests containment in their convex intersection. Collision with that intersection uses a different conservative test in the prototype.

Report joint containment, first sampled exit, maximum excess and size by model, class, clip, speed, distance and retrospective manoeuvre. Save origin accounting and diagnostic flags alongside the unfiltered totals. A quality sensitivity excludes suspected ego duplicates, dimension changes above 20%, class changes and large label gaps. Report every flag and retained denominator. The primary result always preserves all valid observed origins.

| Assumption | Evidence available here | Remaining ambiguity |
|---|---|---|
| Initial position/yaw | Initial body inclusion and sensitivity | Labels reuse the prediction source, so independent estimator error remains unmeasured |
| Scalar speed bound | Future displacement, backward/forward difference disagreement | Finite differences include acceleration and label noise |
| Longitudinal limits | Rear/front body excess and origin-frame displacement | Heading changes and box-size changes can contribute |
| Lateral response | Side excess and measured initial lateral velocity | Pose error, yaw/velocity inconsistency and manoeuvres coexist |
| Heading and rotation | Labelled yaw change, body extents and curvature proxy | No road topology or intent annotations |
| Label quality | Gap, class, size, jump and ego-overlap flags | Flags identify suspects and cannot prove mislabelling |

Retrospective tags describe stopped motion, straight travel, curves, left/right turns, lateral-shift candidates and ambiguous cases. A lane-change/cut-in interpretation also needs ego-relative motion and visual context. Intersection-emergence and adjacent-pass case selections must be inspected against available scene/camera evidence. Record missing examples explicitly. The scenario coverage plan includes newly observed tracks, including first observations without a velocity estimate, immediate turns, ongoing lateral motion, curves and ordinary straight travel.

## Reproduction and adoption

Write runs below `results/<run>/object_coverage/` with per-offset records, per-origin window outcomes, full accounting, configuration, cohort/input/code hashes, aggregate JSON, readable summary and case index. Write to a fresh run directory and publish completion metadata only after all artifacts exist. Interrupted outputs are incomplete and cannot be treated as completed runs.

T033 may retain, revise or reject each model's applicability. A negative development result is sufficient to reject an unrestricted empirical coverage claim. A positive development result requires held-out exposure before adoption. H length is absent from the coverage acceptance criteria.
