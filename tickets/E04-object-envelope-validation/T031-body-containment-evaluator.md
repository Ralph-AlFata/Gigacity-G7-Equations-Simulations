# T031 — Evaluate future body containment in object envelopes

**Type:** Task
**Epic:** E04
**Status:** done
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
- [x] Analytic straight, braking, accelerating and turning fixtures give known containment outcomes.
- [x] A centre inside a region with a protruding corner is reported as a violation.
- [x] Missing truth and track disappearance produce censored or unevaluable records.
- [x] Future-state changes affect evaluation outcomes without changing the origin prediction.
- [x] Saved per-object records reproduce aggregate counts and can drive T032.

## Outcome
Implemented `horizon_pipeline/validation/coverage.py` and the streamed `python -m horizon_pipeline.validation.run_coverage` entry point. Records include full-corner containment, rectangular/radial excess, support reasons, initial failures, sampled exit brackets, horizon outcomes, size and gap sensitivities. Origin accounting retains all rows and independent follower/quality flags. The frozen 0.1 s evaluation grid leaves between-sample motion unverified. Nineteen focused occupancy/evaluation tests pass, including analytic motion, a protruding rotated corner, missing truth, changing future labels, and end-to-end aggregate reproduction from saved records. T019 supplies the development-cohort measurements.
