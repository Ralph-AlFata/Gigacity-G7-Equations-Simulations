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
- [x] The diagnosed counterexamples have explicit outcomes under the revised model.
- [x] Original models and historical callers remain reproducible.
- [ ] Region selection uses no future labels or retrospective tags.
- [x] Numerical approximations and model applicability are documented for E05 contact integration.
- [ ] A frozen configuration and development evidence support the subsequent evaluation.

## Outcome
The shared API now supplies lateral-motion and signed/reverse-motion allowances plus an acceleration-disk comparison. Ten variants were evaluated, including initial-state uncertainty sensitivities. `configs/object_coverage_candidate_v1.json` records the selected provisional state-aware candidate. It has 41 / 42,888 failed complete two-second development windows, median area 481.5 m², and median recorded-plan horizon 0.60 s. Historical model hashes remain unchanged.

The [research findings](../../docs/validation/object_revision_research.md) record scope, sources, diagnostics, raw-velocity comparisons and planning trade-offs. Applicability remains open pending T048's full raw-prefix state semantics. The candidate retains an unvalidated 1 m/s² reverse allowance and a numerical turning approximation. Reserved evaluation remains T050 work.
