# T036 — Replay labelled future contact along a reference

**Type:** Task
**Epic:** E05
**Status:** todo
**Depends on:** T034

## Goal
Compute the first physical contact of the nominal ego footprint following a reference against labelled future object boxes.

## Specification
- Use the uninflated ego footprint at reference poses and the labelled future boxes at supported times.
- Cover every labelled object, including tracks absent from the origin snapshot and tracks excluded by solver policy.
- Return the earliest contact bracket, object IDs, temporal tolerance and numerical status through the cap.
- Truth is supported only where labels and interpolation rules justify it. Record truth_until_s, gaps and unresolved intervals.
- The recorded reference is a geometry and data smoke test. Alpamayo plans provide counterfactual nominal trajectories with surrounding actors replayed from the original recording.

## Acceptance criteria
- [ ] Static obstacle approach matches an analytic contact time within the declared tolerance.
- [ ] Separated adjacent boxes with overlapping enclosing disks remain clear.
- [ ] Mid-interval grazing, a turning object, a newly appearing track and contact at time zero are covered.
- [ ] Clip endings and unsupported label gaps cannot be labelled fully safe.

## Outcome
Pending implementation and evidence.
