# T030 — Package the shared object occupancy models

**Type:** Task
**Epic:** E04
**Status:** todo
**Depends on:** T029

## Goal
Make the T024 object regions reusable by the coverage evaluator and the horizon solver.

## Implementation scope
- Extract current region generation from scripts/t024_real_data_horizons.py into horizon_pipeline while preserving the baseline and prototype entry points.
- Preserve position, yaw, dimensions, class, velocity and track identity. Keep prediction inputs restricted to the selected observation snapshot.
- Expose full-body occupancy, model/regime identity, frame, time grid, source assumptions and object exclusions through an explicit interface.
- Provide versioned configuration for heading-line and turning regimes and all parameter sets. Label the existing lane-map experiment as a zero-heading-error proxy.
- Record absent velocity, follower exclusion and option Y independently. Enabling a per-vehicle turning selection requires an explicit configuration and diagnostic.
- Reuse the same model implementation and effective configuration in T031 and T035.

## Acceptance criteria
- [ ] Prototype and package agree within declared numerical tolerances on worked examples and the saved development cohort.
- [ ] Changing future observations leaves the prediction at its origin unchanged.
- [ ] Initial states, short windows, stopped vehicles and backwards-pointing box headings retain documented behaviour.
- [ ] Future labels are accessed only by evaluators.
- [ ] Focused regression tests exercise the extracted API through both existing prototype callers and the new package.

## Outcome
Pending implementation and evidence.
