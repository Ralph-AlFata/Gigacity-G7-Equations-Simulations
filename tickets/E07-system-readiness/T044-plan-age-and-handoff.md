# T044 — Specify snapshot age, receipt time and plan handoff

**Type:** Decision
**Epic:** E07
**Status:** todo
**Depends on:** T035, T039

## Goal
Define how an inference result anchored at an earlier input snapshot becomes an executable received plan.

## Specification
- Carry observation cutoff, enqueue, service start, model completion, receipt, activation and clip time separately.
- Decide how to trim/rebase an aged trajectory, reconcile its pose with the current ego state, and handle samples with insufficient remaining duration.
- Define which current observations are used when computing H on receipt and preserve T023's once-per-plan decision.
- Define the absolute next-plan deadline, horizon-computation cost, switch latency and any safety-layer reserve.
- State the policy for an already stale result, a late reply and a failed request.
- Version the offline zero-latency comparison separately from receipt-time experiments.

## Acceptance criteria
- [ ] A worked timeline reconciles all clocks and deadlines.
- [ ] The specification prevents treating a snapshot time as a receipt time.
- [ ] Inputs and outcomes for stale and immediately unusable plans are explicit.
- [ ] The chosen policy is reviewable before implementation of the serving experiment.

## Outcome
Pending implementation and evidence.
