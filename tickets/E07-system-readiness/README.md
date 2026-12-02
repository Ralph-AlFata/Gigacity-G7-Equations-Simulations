# E07 — Controller and serving readiness

**Type:** Epic
**Status:** todo
**Depends on:** T028, T035, T039

## Goal
Relate offline validation to the actual controller, plan age, shared inference service and fast safety layer before making a system-readiness claim.

## Execution

1. Define snapshot-to-receipt-to-activation timing and plan handoff in T044.
2. Evaluate the intended lateral controller and derive/test longitudinal tracking in T045.
3. Measure shared-server deadlines and intervention timing in T046.
4. Review the evidence and select the next closed-loop milestone in T047.

## Exit criteria

- [ ] The clock and aged-plan policy is explicit and exercised in timing experiments.
- [ ] Ego tracking and longitudinal assumptions have controller-specific evidence or documented blockers.
- [ ] Readiness claims cite object, contact, generated-plan, controller and timing evidence with their applicability limits.

## Tickets

| ID | Type | Title | Status |
|---|---|---|---|
| [T044](T044-plan-age-and-handoff.md) | Decision | Specify snapshot age, receipt time and plan handoff | todo |
| [T045](T045-ego-controller-and-longitudinal-validation.md) | Task | Validate the ego tube with the intended controller and longitudinal model | todo |
| [T046](T046-serving-and-safety-timing.md) | Experiment | Evaluate queue deadlines and fast safety-layer timing | todo |
| [T047](T047-system-evidence-review.md) | Decision | Review evidence for the next system-building milestone | todo |

## Notes

This is planned work. The December 2026 consolidation merges existing research and infrastructure. Completion of a research ticket records its stated deliverable, while validation outcomes are established by these milestones.
