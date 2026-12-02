# T046 — Evaluate queue deadlines and fast safety-layer timing

**Type:** Experiment
**Epic:** E07
**Status:** todo
**Depends on:** T043, T044

## Goal
Measure whether the computed horizons are serviceable under observed Alpamayo runtimes and a specified safety-layer interface.

## Specification
- Replay multi-vehicle request arrivals with absolute deadlines and measured generation-time distributions.
- Include queueing, input preparation, transport, inference, horizon computation and activation.
- Report immediate service infeasibility separately from queue-induced lateness, with miss rates by scenario and H band.
- Define a fast-layer trigger, action interface and handoff timing. A timing-only model records its assumed reaction performance.
- Measure takeover frequency, trigger lead time, duration and repeated failures. A stronger safety claim requires a tested controller and environment.
- Use T045 before reporting closed-loop vehicle-safety outcomes. Timing feasibility may be evaluated with explicit stand-in assumptions.

## Acceptance criteria
- [ ] Results distinguish snapshot-anchored evaluation and executable receipt-time plans.
- [ ] Late replies, model failures, stale plans and depleted plan duration have explicit outcomes.
- [ ] A scheduler comparison uses identical arrivals and service-time inputs.
- [ ] Conclusions identify whether service latency, queueing or safety-layer assumptions limit the system.

## Outcome
Pending implementation and evidence.
