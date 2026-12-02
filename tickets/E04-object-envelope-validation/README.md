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

- [ ] Full-body containment, first-exit time and excess are reported with censored/missing truth and object-exclusion counts.
- [ ] Heading-line and turning envelopes are compared at identical origins with saved configurations.
- [ ] Independent-cohort evidence and manoeuvre-specific failure cases support an explicit applicability decision.

## Tickets

| ID | Type | Title | Status |
|---|---|---|---|
| [T029](T029-validation-protocol.md) | Decision | Object-envelope validation protocol | done |
| [T030](T030-shared-occupancy-models.md) | Task | Package the shared object occupancy models | done |
| [T031](T031-body-containment-evaluator.md) | Task | Evaluate future body containment in object envelopes | done |
| [T032](T032-manoeuvre-and-data-diagnostics.md) | Task | Attribute coverage failures to manoeuvres and data conditions | todo |
| [T033](T033-object-model-adoption.md) | Decision | Review object-model coverage and applicability | todo |

Existing E03 tickets are reused as the delivery records for T019. Their updated specifications link to this milestone. IDs and historical paths remain stable.

## Notes

This is planned work. The December 2026 consolidation merges existing research and infrastructure. Completion of a research ticket records its stated deliverable, while validation outcomes are established by these milestones.
