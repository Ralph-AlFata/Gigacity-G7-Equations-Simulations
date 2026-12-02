# T041 — Generate resumable Alpamayo trajectories at clip snapshots

**Type:** Task
**Epic:** E06
**Status:** todo
**Depends on:** T040

## Goal
Download the manifest's clip inputs and run the model at each requested instant, saving all trajectory samples.

## Specification
- Reuse the feature fetcher and pinned dataset manifest. Download only the required label/calibration/history/camera assets.
- Build each input from the specified history and camera frames at or before its cutoff.
- Run the exact model revision and settings from T039. Save raw local-frame outputs and sample identities before coordinate conversion.
- Match the current importer contract with run.json and t_<t0_us:09d>.npz containing clip_id, t0_us, pred_xyz (1,1,S,64,3) and pred_rot (1,1,S,64,3,3). A changed model output contract needs an explicit adapter and version.
- Record synchronized inference timing, warm-up status, start/end timestamps, retries, sampling settings and the model input cutoff.
- Write outputs atomically and checkpoint successful snapshots. Resume only compatible outputs with valid checksums.
- Keep failed requests in the batch ledger with reasons so success-only reporting cannot change the denominator.

## Acceptance criteria
- [ ] Every requested snapshot/sample is complete, failed or explicitly skipped.
- [ ] Restarting a partially completed batch preserves validated completed outputs.
- [ ] A future-frame perturbation cannot affect an earlier model input.
- [ ] Timestamp units, rotation validity, output shapes and finite values are checked.
- [ ] Timing clearly identifies preprocessing, generation and serialization boundaries.

## Outcome
Pending implementation and evidence.
