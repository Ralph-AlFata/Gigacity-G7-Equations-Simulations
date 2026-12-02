# E06 — Runpod Alpamayo experiment

**Type:** Epic
**Status:** todo
**Depends on:** T029

## Goal
Run the user's hosted Alpamayo model on selected dataset clips at multiple snapshots, preserve all generated samples, and evaluate the same envelope and contact algorithms on those model trajectories.

## Execution

1. Specify clips, camera/history inputs, snapshot times, samples and cohort roles in T039.
2. Prepare the model runtime in T040, generate restartable batches in T041 and verify imported alignment in T042.
3. Run the accepted validation machinery on generated plans and matched recorded references in T043.

## Exit criteria

- [ ] A smoke batch and frozen evaluation batch reconcile requested, completed, failed and censored identities.
- [ ] Model/runtime, dataset, camera configuration, ego source, input cutoff and all raw samples have recorded provenance.
- [ ] The generated-plan report includes coverage, contact outcomes, H usefulness, source comparisons and independent exposure.

## Tickets

| ID | Type | Title | Status |
|---|---|---|---|
| [T039](T039-clip-and-snapshot-manifest.md) | Task | Define the Runpod clip and snapshot experiment manifest | todo |
| [T040](T040-runpod-model-runtime.md) | Task | Prepare a reproducible Alpamayo runtime on Runpod | todo |
| [T041](T041-snapshot-trajectory-batch.md) | Task | Generate resumable Alpamayo trajectories at clip snapshots | todo |
| [T042](T042-artifact-import-and-alignment.md) | Task | Transfer Runpod outputs and verify reference alignment | todo |
| [T043](T043-generated-plan-validation.md) | Experiment | Validate envelopes and contact horizons on Alpamayo plans | todo |

## Notes

This is planned work. The December 2026 consolidation merges existing research and infrastructure. Completion of a research ticket records its stated deliverable, while validation outcomes are established by these milestones.
