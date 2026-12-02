# E05 — Contact validation

**Type:** Epic
**Status:** todo
**Depends on:** T014, T030

## Goal
Measure whether a nominal ego reference would touch a labelled future object at or before its assigned contact horizon, and explain failures and conservatism.

## Execution

1. Establish interval-covered geometry in T034 and integrate the revised solver into the runner in T035.
2. Build the truth-contact kernel in T036 and attribution/censoring in T037.
3. Complete T015 using those components, then run T016 and inspect cases with T017.
4. Review conditional contact validity and limitations in T038.

## Exit criteria

- [ ] Every plan has a horizon, numerical status, supported truth interval and attributed contact outcome.
- [ ] Raw and excluded objects reconcile, and failures caused by observed-but-excluded objects remain visible.
- [ ] Recorded-path smoke results and comparison-method reports are reproducible. Generated-plan evidence follows in E06.

## Tickets

| ID | Type | Title | Status |
|---|---|---|---|
| [T034](T034-continuous-time-contact-geometry.md) | Task | Establish contact geometry and interval coverage | todo |
| [T035](T035-revised-horizon-runner.md) | Task | Integrate revised contact horizons into the runner | todo |
| [T036](T036-truth-contact-kernel.md) | Task | Replay labelled future contact along a reference | todo |
| [T037](T037-contact-attribution-and-censoring.md) | Task | Join contact outcomes with horizons and prediction evidence | todo |
| [T038](T038-contact-evidence-review.md) | Decision | Review contact validity and remaining model failures | todo |

Existing E03 tickets are reused as the delivery records for T015, T016, T017. Their updated specifications link to this milestone. IDs and historical paths remain stable.

## Notes

This is planned work. The December 2026 consolidation merges existing research and infrastructure. Completion of a research ticket records its stated deliverable, while validation outcomes are established by these milestones.
