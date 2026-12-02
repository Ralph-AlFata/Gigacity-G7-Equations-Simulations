# T031 — Evaluate future body containment in object envelopes

**Type:** Task
**Epic:** E04
**Status:** todo
**Depends on:** T030

## Goal
Measure whether each object's labelled future body stays inside its predicted occupancy at each available future time.

## Inputs and outputs
Read a scene, origin selection and frozen model configuration. Write object-envelope rows and run metadata under results/<run>/object_coverage/.
Keys include clip, track, origin tick, prediction time, model and configuration hash.

## Specification
- Predict from the eligible state at the origin, then compare with labelled future geometry over offsets up to 6.4 s.
- Evaluate the full oriented vehicle box. Check every corner against convex rectangular occupancy and document conservative treatment for other supported shapes.
- Record first exit bracket, per-axis excess, maximum excess, body containment and horizon-wise joint containment.
- Track initial failures separately from later departures. Record truth support, label gaps, ended tracks and censored windows without extrapolating missing labels.
- Preserve excluded and unevaluable objects in accounting with explicit reasons.
- Keep numerical tolerance and label-quality sensitivity separate from the primary configured bounds.

## Acceptance criteria
- [ ] Analytic straight, braking, accelerating and turning fixtures give known containment outcomes.
- [ ] A centre inside a region with a protruding corner is reported as a violation.
- [ ] Missing truth and track disappearance produce censored or unevaluable records.
- [ ] Future-state changes affect evaluation outcomes without changing the origin prediction.
- [ ] Saved per-object records reproduce aggregate counts and can drive T032.

## Outcome
Pending implementation and evidence.
