# T033 — Review object-model coverage and applicability

**Type:** Decision
**Epic:** E04
**Status:** todo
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
- [ ] Record accepted applicability conditions, unsupported cases and each assumption's evidence.
- [ ] Apply the T029 target or state that evidence is insufficient.
- [ ] Evidence from a development revision is distinguished from held-out results.
- [ ] The decision can retain, revise or reject a model. Completion records a research decision without asserting deployment safety.
- [ ] Follow-up implementation is ticketed only when supported by the diagnosis.

## Outcome
Pending implementation and evidence.
