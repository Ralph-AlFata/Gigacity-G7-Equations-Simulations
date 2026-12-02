# T016 — Horizon usefulness and nominal contact experiment

**Type:** Experiment
**Epic:** E03
**Status:** todo
**Depends on:** T015, T019, T035

## Question
For identical evaluation origins, how useful are the horizon methods, how often does nominal contact occur before H, and which object assumptions or scope exclusions explain failures?

## Protocol and cohort

Follow T029. Use the five existing clips for development and regression, then a frozen disjoint cohort with independent exposure accounting. Keep reference source, camera configuration, ego source and method identifiable. E06 supplies generated plans for the later T043 campaign.

## Method

- Run baseline, revised heading-line and turning comparisons under recorded effective configurations.
- Compare methods at common origins, preserving every eligible sample and failed/unevaluable case.
- Use the T015 evaluator and T019 object coverage outputs.
- Record differences introduced by the T034 numerical interval method.
- Inspect failures and representative short-horizon cases through T017.

## Metrics

- H distribution including lower tail, median, mean, capped fraction, zero-duration plans and shares below measured inference times.
- Contact-before-H by used_by_solver, observed_but_excluded, unobserved, new and overall.
- First-contact times, first-envelope-exit times, prediction excess, slack and censoring.
- Per-clip and manoeuvre breakdowns, speed/distance bands, limiting objects and data-quality flags.
- Confidence intervals accounting for clip/drive/encounter dependence. Report raw counts and independent exposure.
- For generated references, sample spread within a snapshot with a shared-snapshot dependence flag.

## Outputs

Write versioned per-plan tables, summary.json, summary.md, figures and a case index under results/<run>/. Save code/input/configuration hashes and the exact reproduction command.

## Acceptance criteria

- [ ] Aggregate totals reproduce from saved per-plan/per-object data.
- [ ] Every failure and exclusion is listed with its cause and run identity.
- [ ] Capped horizons and censored slack have explicit treatment.
- [ ] Conclusions evaluate both coverage/contact validity and horizon usefulness.
- [ ] T038 can make an evidence-based research decision using these outputs.

## Outcome
Pending implementation and experiment. Historical T024/T028 horizon-length results remain comparison evidence.
