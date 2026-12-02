# T042 — Transfer Runpod outputs and verify reference alignment

**Type:** Task
**Epic:** E06
**Status:** todo
**Depends on:** T041

## Goal
Bring generated trajectories into the existing scene/reference pipeline with checked coordinate and time alignment.

## Specification
- Transfer a manifest and checksummed per-clip outputs while preserving raw outputs for audit.
- Reuse horizon-reference alpamayo and reference.format validation. Preserve every sample and the original input snapshot.
- Check the loader-frame inverse, rear-axle origin, quaternion/matrix convention, timestamp units, 1 ms tick matching and inserted step zero.
- Review initial position, heading and speed consistency against the chosen scene ego source. Record discontinuities.
- Replay a known recorded trajectory through the export/import transforms to isolate alignment errors from model error.
- Record missing snapshots and rejected samples in an import ledger. Inspect representative plans over cameras and scene boxes.
- Existing old/ Runpod artifacts require an explicit provenance/format adapter before reuse in this experiment.

## Acceptance criteria
- [ ] A generated smoke batch imports through normal CLI entry points and round-trip alignment checks pass.
- [ ] Source camera set, ego source, model revision and cutoff remain attached to imported references.
- [ ] All requested identities reconcile with the Runpod batch ledger.
- [ ] Raw and imported outputs can be traced by checksums and run IDs.

## Outcome
Pending implementation and evidence.
