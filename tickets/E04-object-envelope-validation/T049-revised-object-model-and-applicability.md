# T049 — Revise object occupancy and observable applicability

**Type:** Task
**Epic:** E04
**Status:** in-progress
**Depends on:** T048

## Goal
Build a versioned revision that addresses the demonstrated state and manoeuvre failures while retaining useful region size.

## Scope
- Incorporate the initial state sets supported by T048, including measured lateral motion and ambiguity at low speed.
- Decide how turning, body rotation and potential reversal enter the region. Preserve the original three models as reproducible comparisons.
- If selecting a restricted heading-line regime, use observable origin/past inputs and an explicit fallback. Evaluate false eligibility on curves, immediate turns and merging candidates.
- Assess whether available map/route geometry is necessary and whether it can be supplied causally. Record unavailable inputs explicitly.
- Compare development coverage, first exit, region size and the existing horizon experiments. Freeze the revision and parameters before reserved-cohort exposure.

## Acceptance criteria
- [ ] The diagnosed counterexamples have explicit outcomes under the revised model.
- [ ] Original models and historical callers remain reproducible.
- [ ] Region selection uses no future labels or retrospective tags.
- [ ] Numerical approximations and model applicability are documented for E05 contact integration.
- [ ] A frozen configuration and development evidence support the subsequent evaluation.

## Outcome
Pending T048. T019 supports revision of unrestricted heading-line use.
