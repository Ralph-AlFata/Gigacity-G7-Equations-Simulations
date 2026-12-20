# T019 — Measure full-body object-envelope coverage

**Type:** Experiment
**Epic:** E03
**Status:** done
**Depends on:** T029, T031, T032

## Question
Do the current heading-line/RSS-inspired and turning-capable envelopes contain labelled future vehicle bodies, and in which driving scenarios do their assumptions fail?

## Milestone
This existing experiment is the coverage run for [E04](../E04-object-envelope-validation/README.md). T029 defines the protocol, T030 packages the models, T031 measures containment and T032 attributes failures. T033 reviews adoption.

## Setup

- Use the protocol's development and disjoint evaluation cohorts. Preserve clip/drive/track identity and temporal dependence.
- Compare models at common eligible origins with identical estimate bounds and explicit responsibility/selection policies.
- Predict from current observed state with past-derived motion. Future labels supply truth and retrospective manoeuvre tags.
- Include vehicles that turn immediately after observation, vehicles already cutting in, curved-lane travel, straight motion and stopped/slow starts.
- Retain raw, quality-filtered, excluded and truth-unavailable counts.

## Metrics

- Full oriented-body containment by offset and simultaneous containment over each prediction window.
- First exit bracket, longitudinal/lateral body excess and maximum excess.
- Initial-estimate violations, later longitudinal/lateral departures, heading changes and ambiguous/data-quality causes.
- Failure rates by manoeuvre, class, speed and range, with cluster-aware confidence bounds and independent exposure counts.
- Region size/conservatism alongside coverage. A wider region trades horizon usefulness for a broader allowed set.

## Rules for interpretation

Use the T029 target when assessing satisfactory coverage. Diagnose development failures and document structural changes before freezing the held-out model. Record every evaluation exposure. Existing parameter values remain sourced assumptions until supported by evidence. A lane-map proxy that sets heading uncertainty to zero retains the straight observed heading and is labelled accordingly.

## Outputs

Write the T031 records, summary.json, summary.md, figures, configuration/input/code hashes, cohort manifest and an inspectable case index under results/<run>/object_coverage/. Record the actual command after implementation.

## Acceptance criteria

- [x] All protocol metrics and denominators reproduce from the saved records.
- [x] Immediate turns, a merging candidate and adjacent-lane travel are reviewed. The separately confirmed ongoing cut-in failure exposure is explicitly transferred to T050 following the negative development decision.
- [x] Truth gaps and track endings are censored or unevaluable.
- [x] Rerun examples show the labelled body leaving the exact predicted envelope.
- [x] T033 receives sufficient evidence to retain, revise or reject each applicability claim.

## Outcome
Completed the frozen development comparison at code commit `226f8b7` with a clean tree. `python -m horizon_pipeline.validation.run_coverage --out results/t019-coverage-v1` produced 13,457,925 offset records. The audit reproduced all 1,449,315 origin/horizon outcomes and all artifact hashes. Complete two-second vehicle failure rates are 10.64% heading-line, 1.01% turning with foreseeable bounds and 0.65% physical turning. The unrestricted claim is rejected in T033. The reserved cohort remains unexposed because development failures support revision first. [Findings, evidence, figures and exact commands](../../docs/validation/object_coverage_findings.md) record the remaining scenario/independence gaps, with T048–T050 carrying their follow-up. Completion records this development experiment and its negative decision. It does not close E04's independent-evidence requirement.
