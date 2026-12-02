# T034 — Establish contact geometry and interval coverage

**Type:** Task
**Epic:** E05
**Status:** todo
**Depends on:** T030

## Goal
Prevent between-sample contacts from being missed by the revised horizon and retrospective contact calculations.

## Specification
- Reuse oriented-box separating axes and supported rectangle/disk predicates with one touching convention.
- Add a conservative interval method or justified motion-dependent inflation that covers translation, rotation and envelope growth.
- Distinguish certified-clear intervals, observed contact brackets and unresolved intervals. An unresolved interval returns a conservative bound and explicit status.
- Handle yaw wrapping, interpolation, zero-duration plans, contact at receipt and truth gaps.
- Preserve baseline results as a historical comparison. Any correction affecting baseline calculations receives a method version and recorded numerical differences.
- Inspect old/horizonlab/core.py for its interval-subdivision strategy before introducing a new approach.

## Acceptance criteria
- [ ] A grazing contact between two clear grid endpoints is detected or conservatively bounded.
- [ ] Rotating-box contact, tangency and high relative speed have regression cases.
- [ ] Reducing resolution does not turn an unresolved interval into an unsupported clearance claim.
- [ ] The output provides temporal precision and numerical status separately from model assumptions.

## Outcome
Pending implementation and evidence.
