# T033 — Review object-model coverage and applicability

**Type:** Decision
**Epic:** E04
**Status:** done
**Depends on:** T019

## Goal
Decide which object assumptions are satisfactory for the next experimental stage using T019 evidence.

## Decision inputs
- Frozen protocol, independent exposure, confidence bounds, per-manoeuvre violations and region size.
- Compare heading-line and turning envelopes at common origins. Report conditional coverage for supported cases and overall coverage across the cohort.
- Review the zero-initial-lateral-speed assumption, response-clock origin, fixed heading with sideways allowance, body rotation and curvature constraints.
- Assess whether an ongoing cut-in requires measured lateral state, whether intersections require turning envelopes, and whether road-aware candidate paths are necessary.
- Any prediction-time model selector needs observable inputs, a fallback region and an evaluation of misclassification.

## Acceptance criteria
- [x] Record accepted applicability conditions, unsupported cases and each assumption's evidence.
- [x] Apply the T029 target or state that evidence is insufficient.
- [x] Evidence from a development revision is distinguished from held-out results.
- [x] The decision can retain, revise or reject a model. Completion records a research decision without asserting deployment safety.
- [x] Follow-up implementation is ticketed only when supported by the diagnosis.

## Outcome
The development decision is **revise before adoption**. Retain all three configurations as comparisons and reject unrestricted heading-line applicability. Turns show structural departures, while early failures in both turning variants also implicate initial-state estimates, low-speed direction semantics and label reconstruction. The provisional 1%/95% research criterion remains unconfirmed because exposure is dependent and truth is censored. No current model is adopted as a validated safety envelope. [The detailed decision](../../docs/validation/object_coverage_findings.md) links the evidence and reviewed cases. T048 audits state uncertainty, T049 freezes a revision, and T050 evaluates it on reserved clips. E04 remains in progress for those requirements.
