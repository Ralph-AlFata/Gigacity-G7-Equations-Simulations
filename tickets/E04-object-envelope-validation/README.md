# E04 — Object-envelope coverage

**Type:** Epic
**Status:** in-progress
**Depends on:** T024, T025, T028

## Goal
Measure whether the labelled future body of each observed vehicle stays inside the region predicted at the observation origin. Establish applicability conditions before adopting the motion assumptions.

## Execution

1. Freeze the protocol and cohort definitions in T029.
2. Package the current occupancy models once in T030, then build body-containment measurements in T031.
3. Diagnose turns, curves, ongoing cut-ins and data artefacts in T032.
4. Run the existing T019 experiment against those interfaces and record the adoption decision in T033.

## Exit criteria

- [x] Full-body containment, first-exit time and excess are reported with censored/missing truth and object-exclusion counts.
- [x] Heading-line and turning envelopes are compared at identical origins with saved configurations.
- [ ] Independent-cohort evidence and manoeuvre-specific failure cases support an explicit applicability decision.

## Tickets

| ID | Type | Title | Status |
|---|---|---|---|
| [T029](T029-validation-protocol.md) | Decision | Object-envelope validation protocol | done |
| [T030](T030-shared-occupancy-models.md) | Task | Package the shared object occupancy models | done |
| [T031](T031-body-containment-evaluator.md) | Task | Evaluate future body containment in object envelopes | done |
| [T032](T032-manoeuvre-and-data-diagnostics.md) | Task | Attribute coverage failures to manoeuvres and data conditions | done |
| [T033](T033-object-model-adoption.md) | Decision | Review object-model coverage and applicability | done |
| [T048](T048-snapshot-uncertainty-and-slow-motion.md) | Experiment | Audit snapshot uncertainty and slow-motion failures | in-progress |
| [T049](T049-revised-object-model-and-applicability.md) | Task | Revise object occupancy and observable applicability | in-progress |
| [T050](T050-frozen-model-evaluation.md) | Experiment | Evaluate the frozen revision and review applicability | todo |

Existing E03 tickets are reused as the delivery records for T019. Their updated specifications link to this milestone. IDs and historical paths remain stable.

## Notes

The first development pass is complete and rejects unrestricted model adoption. The [findings](../../docs/validation/object_coverage_findings.md) include the negative result, exact commands and figures. E04 remains in progress because model revision, confirmed cut-in exposure and independent evaluation remain open in T048–T050. The 20 reserved clips remain unexposed.

T048–T049 now include [ten development revision variants](../../docs/validation/object_revision_research.md), raw-timestamp and velocity-sensitivity audits, and a recorded-plan horizon comparison. The provisional candidate is frozen in `configs/object_coverage_candidate_v1.json`. Full raw-prefix state construction and independent evaluation remain open.
