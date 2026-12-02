# T037 — Join contact outcomes with horizons and prediction evidence

**Type:** Task
**Epic:** E05
**Status:** todo
**Depends on:** T031, T035, T036

## Goal
Give each plan a traceable contact outcome and connect it to assumptions, perception scope and exclusions.

## Specification
- Join by run, clip, reference, origin tick and sample. Define unsafe when a confirmed contact occurs at or before H, safe when the entire prefix is clear, and unknown when truth or numerics are insufficient.
- Attribute objects using origin-time evidence as used_by_solver, observed_but_excluded, unobserved or new. Retain exclusion reasons, including missing velocity and follower responsibility.
- Report earliest contacts for each group and overall. Preserve simultaneous contacts.
- Connect known-object region exits from T031 to contact outcomes. A region exit without contact remains a prediction violation.
- Compute H_star - H when observable. Store censoring indicators and lower bounds where full contact time is unavailable.
- Carry flags for nominal ego replay, fixed surrounding-actor replay and truth support into output metadata.

## Acceptance criteria
- [ ] Every plan and exclusion appears in reconciled accounting.
- [ ] Excluded visible objects remain distinguishable from used prediction objects.
- [ ] A no-contact outcome with an envelope violation retains both facts.
- [ ] Censored slack is distinguishable from an exact measurement.

## Outcome
Pending implementation and evidence.
