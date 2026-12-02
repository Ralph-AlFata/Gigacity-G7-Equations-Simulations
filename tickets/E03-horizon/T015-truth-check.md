# T015 — Contact validation against the labelled future

**Type:** Task
**Epic:** E03
**Status:** todo
**Depends on:** T035, T036, T037

## Goal
Deliver the contact evaluator coordinated by [E05](../E05-contact-validation/README.md). For each plan and its H, determine whether the nominal ego footprint contacts a labelled future object before or at H.

## Delivery breakdown

- T034 establishes conservative interval coverage and contact conventions.
- T035 supplies the revised horizon run with solver inclusion/exclusion records.
- T036 computes truth-contact brackets along each reference.
- T037 joins horizons, object-envelope evidence, attribution and censoring.

## Inputs and outputs

Read the scene, reference, effective solver configuration and horizon run. Write safety.parquet and run metadata beside horizons.parquet, with one outcome per clip, origin tick, sample and reference source. Keep auxiliary per-contact and per-object diagnostics traceable.

## Specification

- Place the uninflated scene footprint at the plan's rear-axle pose. Report nominal plan contact as an object-side replay result.
- Replay all labelled objects at supported future times, including objects excluded by solver policy.
- Attribute objects at the origin as used_by_solver, observed_but_excluded, unobserved or new. Preserve missing-velocity and follower exclusions.
- Record the earliest contact brackets overall and by group, contact IDs, H_star, numerical status and truth support.
- Mark unsafe for confirmed contact at or before H, safe for an entirely clear supported prefix, and unknown for insufficient truth or unresolved numerics.
- Store exact or censored slack and connect envelope exits from T031 even when there is no contact.
- Use interval coverage from T034 so grazing or rotating-body contacts between grid samples are handled.

## Interpretation

The surrounding objects replay their original reactions to the real vehicle. The recorded reference exercises geometry and data consistency. Generated references in E06 permit nominal counterfactual contact evaluation. Controller tracking is addressed in T045, while receipt-time execution is specified in T044.

## Acceptance criteria

- [ ] T036 and T037 acceptance cases pass through the normal evaluator entry point.
- [ ] All input plans, excluded objects and unavailable truth reconcile with reported counts.
- [ ] Results retain uncertainty and censoring.
- [ ] A reproducible invocation and effective configuration are recorded.
- [ ] T017 can inspect representative failures, excluded-object contacts and censored cases.

## Outcome
Pending implementation and evidence. The baseline-only specification was replaced on 2 December 2026 after the T024–T028 research consolidation.
