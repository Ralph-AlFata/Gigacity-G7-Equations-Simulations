# T035 — Integrate revised contact horizons into the runner

**Type:** Task
**Epic:** E05
**Status:** todo
**Depends on:** T014, T030, T034

## Goal
Run the revised object regions and T028 ego tube through the existing one-H-per-plan entry point.

## Specification
- Add the revised method alongside baseline in the solver registry. Extend inputs to carry yaw, class and footprint information while preserving existing callers.
- Select the controller, disturbances, linearisation margins, longitudinal allowance, model regime and responsibility rules from a saved effective configuration.
- Record all objects considered and all exclusions by reason, including missing velocity and follower responsibility.
- Write the limiting object or simultaneous limiting objects, first-overlap bracket, H, cap reason and numerical status for every reference sample.
- Reproduce the saved T028 development results before enabling interval protection. Quantify changes introduced by continuous-time coverage.
- Keep each plan's H fixed after its observation snapshot. Process recorded and Alpamayo references with the same solver interface.

## Acceptance criteria
- [ ] CLI and normal runner entry points support both methods and all samples.
- [ ] Origin-level causality checks pass, including revised-model inputs.
- [ ] Provenance links scene, reference, code and every effective parameter to each run.
- [ ] Regression differences from T028 are explained and saved.

## Outcome
Runner integration remains pending. A 2 December precursor experiment implements
directional ego-footprint support in `horizon_pipeline/directional.py` and compares
it using `scripts/compare_directional_horizons.py`. With the frozen object candidate
and unchanged uncertainty allowances, 272/1,005 horizons improve relative to the
per-clip-radius-corrected baseline, none worsen, and mean H increases by 0.0226 s.
The median remains 0.60 s. Historical fixed-radius padding was too small on two
vehicle platforms. This experiment does not complete T034 or the acceptance criteria
above; see [the research record](../../docs/validation/object_revision_research.md#removing-avoidable-ego-geometry-padding).
