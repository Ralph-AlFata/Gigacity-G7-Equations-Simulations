# T048 — Audit snapshot uncertainty and slow-motion failures

**Type:** Experiment
**Epic:** E04
**Status:** in-progress
**Depends on:** T033

## Goal
Explain the early coverage failures shared by heading-line and turning models before selecting new uncertainty bounds.

## Evidence motivating the work
T019 found 277 failed complete two-second windows across 81 tracks even with the physical envelope. Of the 4,563 heading-line failures, 2,512 start below 0.5 m/s. Independent position, heading and velocity estimation errors remain unmeasured. See [the development findings](../../docs/validation/object_coverage_findings.md).

## Scope
- Inspect original sighting timestamps, offline world reconstruction and backward-derived velocity around saved failures, including b789fab8/69/tick81 and b4d979af/9/tick50.
- Measure low-speed heading-direction flips, reverse displacement, box-heading/velocity inconsistency and finite-difference sensitivity using only past observations in any proposed estimator.
- Compare raw-label, scene-grid and quality-supported evaluations, preserving every original denominator and making source dependencies explicit.
- Separate estimator error, physical acceleration and annotation effects where evidence permits. Mark unresolved causes and identify what independent sensing truth would resolve them.
- Propose initial state sets and causal estimation choices from development evidence. Record coverage and region-size effects before any held-out use.

## Acceptance criteria
- [ ] Every major early-failure class has a reproducible case and an assessment of competing causes.
- [ ] Proposed state estimation remains causal at the chosen raw-sighting cutoff.
- [ ] Slow/reversing vehicles have explicit direction and uncertainty semantics.
- [ ] Parameter choices and their evidence are recorded without treating label self-comparison as independent perception validation.

## Outcome
Pending. The reserved evaluation cohort remains unexposed.
