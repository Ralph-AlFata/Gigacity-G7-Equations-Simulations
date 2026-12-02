# T043 — Validate envelopes and contact horizons on Alpamayo plans

**Type:** Experiment
**Epic:** E06
**Status:** todo
**Depends on:** T033, T038, T042

## Goal
Evaluate the horizon method on actual generated intentions at several clip instances using the validated evaluation machinery.

## Method
- Run the accepted and comparison object models and the configured ego tube on every generated sample through T035.
- Run nominal contact replay and attribution through T015/T037. Reuse object coverage at matching origins and keep the three result tables linked.
- Compare Alpamayo and recorded references at common origin ticks. Report each source and camera configuration with its own denominator.
- Report model validity, H distributions, limiting objects, contact-before-H rates, slack, censoring and sample-to-sample spread.
- Preserve clip/snapshot/sample clustering in uncertainty calculations. Record model-generation failures alongside eligible evaluation counts.
- Review intersections, immediate turns and cut-ins explicitly. A generated ego path changes the encounter geometry even when the surrounding recorded trajectories are identical.
- Retain input cutoff and inference timing. This experiment uses snapshot-anchored offline replay. Receipt-time execution needs T044.
- Surrounding actors replay their original recordings. Controller tracking and actors' counterfactual reactions require later closed-loop experiments.

## Acceptance criteria
- [ ] A smoke run precedes the frozen evaluation cohort.
- [ ] Every failure is reproducible from model outputs, scene, configuration and code version.
- [ ] The report compares envelope coverage and contact outcomes alongside H usefulness.
- [ ] Claims state offline/counterfactual scope and effective independent exposure.
- [ ] Update the report's evidence and model decision with observed limitations.

## Outcome
Pending implementation and evidence.
