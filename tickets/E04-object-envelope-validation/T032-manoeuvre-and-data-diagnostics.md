# T032 — Attribute coverage failures to manoeuvres and data conditions

**Type:** Task
**Epic:** E04
**Status:** done
**Depends on:** T031

## Goal
Explain which assumptions fail and inspect the intersection case before adopting a vehicle model.

## Specification
- Define reproducible evaluation-only tags for straight travel, curves, left/right turns, lane changes and cut-ins. Preserve ambiguous cases.
- Future motion may identify a retrospective manoeuvre tag. A prediction-time regime selector may use only information available at the origin.
- Show initial state uncertainty, longitudinal displacement, heading change, sideways motion and body rotation alongside each failure.
- List suspected duplicate ego labels, identity changes, inconsistent boxes and poor temporal support. Report raw and quality-filtered results with every exclusion count.
- Produce inspectable examples of a vehicle emerging from an intersection and turning immediately, an ongoing cut-in, and an ordinary adjacent-lane pass.
- Use the Rerun viewer where available to display the predicted region, labelled future and first exit. Include a reproducible case list.

## Acceptance criteria
- [x] Every failure maps to a record, a case selection and the exact model configuration.
- [x] Attribution preserves uncertainty and permits multiple causes.
- [x] Manoeuvre tags cannot leak into prediction inputs.
- [x] Filtering cannot erase the unfiltered failure totals.

## Outcome
Implemented retrospective geometry tags and overlapping state/quality flags in the evaluator, plus `validation/inspect_coverage.py` for exact-envelope figures, Rerun recordings and calibrated camera sheets. `validation/audit_coverage.py` reconstructs all window outcomes from saved offsets. Reviewed an intersection right turn, a highway merging candidate, an adjacent-lane pass and noisy/occluded labels. Exact lane identity and cut-in timing remain uncertain and are recorded as exposure gaps. Raw failures and filtered denominators remain separate. See [findings and case manifest](../../docs/validation/object_coverage_findings.md). The focused occupancy/evaluation/export tests pass, including PNG and Rerun generation.
