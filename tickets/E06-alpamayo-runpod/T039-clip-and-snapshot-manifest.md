# T039 — Define the Runpod clip and snapshot experiment manifest

**Type:** Task
**Epic:** E06
**Status:** todo
**Depends on:** T029

## Goal
Specify a reproducible batch that downloads selected clips, constructs causal model inputs and identifies every requested trajectory sample.

## Specification
- Record dataset revision, clip IDs, cohort role, selection seed, required features and scenario coverage. Reuse the catalog and feature registry.
- Record the Alpamayo model and code revisions, ego source, camera names, history interval, snapshot times, output cadence, sample count and seeds.
- Begin with a development smoke cohort and a disjoint evaluation cohort. Snapshot spacing and sample count are explicit experiment settings.
- Require complete input history before each snapshot. Handle clip-end truth truncation explicitly and report the excluded or censored snapshots.
- Input cameras and motion history stop at the snapshot cutoff. Future labels are evaluator data.
- Reconcile the model loader's ego source and frame with the scene used for evaluation. Record online/offline pose differences as experiment factors.
- Include projected storage, GPU-memory requirements, batch size and runtime estimates for later environment selection.

## Acceptance criteria
- [ ] Every requested (clip, snapshot, sample) has a stable identity.
- [ ] The manifest is immutable for a run and can be hashed.
- [ ] Camera subsets and ego sources cannot be silently interchanged.
- [ ] Input eligibility, download failures and incomplete truth have explicit accounting.

## Outcome
Pending implementation and evidence.
