# T017 — Inspect occupancy envelopes, horizons and contact in Rerun

**Type:** Task
**Epic:** E03
**Status:** todo
**Depends on:** T010, T015, T031, T035

## Goal
Extend the existing scene viewer so a reader can inspect the exact geometry and evidence used in coverage and contact validation.

## Specification

- Use the existing clip_time timeline and world/reference, world/horizon and world/safety entity hierarchy.
- Show the selected reference sample, nominal ego box and tracking-inflated ego region at selected prediction offsets.
- Show the same predicted object regions used by T030/T035, their model/regime and solver exclusion reasons.
- Overlay labelled future boxes for retrospective inspection, with the prediction origin and evaluation time clearly visible.
- Mark first envelope exit, horizon bracket, limiting objects and first confirmed contact.
- Display censored truth and unresolved numerical intervals explicitly.
- Load cases from the saved run and failure index. Switching samples or origins preserves their run/configuration identity.

## Acceptance criteria

- [ ] Viewer reads baseline and revised runs and supports multiple samples.
- [ ] Synthetic logging tests cover region, contact and uncertainty entity paths.
- [ ] Inspect a straight pass, immediate intersection turn, ongoing cut-in, excluded-object contact and truncated-truth case when available.
- [ ] The first predicted overlap and first labelled contact are distinguishable in the display.
- [ ] Record the command and case identities used for visual review.

## Outcome
Pending implementation. E05 uses this ticket for inspectable validation evidence.
