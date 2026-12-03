# Tickets

Project tracker for the clearance-horizon pipeline. Goal: measure the clearance horizon H and validate current equations. We start with minimal
and simplest equations, then build up complexity to increase accuracy and reduce uncertainty to be able to push horizon H further. Current experimentation is on PhysicalAI-AV clips with Alpamayo trajectories, to decide the inference-time budget.

## Current workflow

Start with [the validation roadmap](VALIDATION_ROADMAP.md). Object-envelope coverage (E04) and nominal contact validation (E05) are the immediate milestones. E06 specifies the later Runpod Alpamayo experiment, followed by controller and serving readiness in E07.

The 2 December 2026 consolidation delivers the existing runner, research scripts, report and ego tube. A completed research ticket records its implementation or investigation. The first E04 development run is complete. Its decision requires revision before model adoption, with state uncertainty, a frozen revision and further evaluation tracked in T048–T050. The T048–T049 development revision now has 0.096% complete two-second failures and a 0.60 s median recorded-plan horizon. Full raw-prefix state semantics, independent evaluation, contact and system validity remain open.

## Structure

```
tickets/
  README.md                 ← this file: conventions + the tracker table
  _templates/               ← copy one of these to start a new epic or ticket
  E01-<epic-slug>/
    README.md               ← the epic (from _templates/epic.md)
    T001-<ticket-slug>.md   ← tickets in this epic
    T002-<ticket-slug>.md
  E02-<epic-slug>/
    ...
```

Two levels only: **epic folder → ticket file**. Anything smaller than a ticket is a
checklist item inside the ticket, not a nested folder.

## Ticket types

| Type | Use it for | Template | Done when |
|---|---|---|---|
| Epic | A milestone grouping related tickets (e.g. "Data layer") | `epic.md` | All its tickets are done and its exit criteria hold |
| Task | Building or changing code | `task.md` | Acceptance criteria pass, with automated and visual evidence where applicable |
| Spike | Answering a question by investigation (docs, data, literature) | `spike.md` | The question has an answer with evidence |
| Decision | Choosing between options and recording why | `decision.md` | A choice is recorded with its consequences |
| Experiment | Running the pipeline to produce numbers | `experiment.md` | Results are saved, reproducible, and interpreted |
| Bug | Something that is wrong | `bug.md` | Fixed, with a test that would have caught it |

## Conventions

- **IDs** are global and never reused: epics `E01, E02, …`, tickets `T001, T002, …`
  (ticket numbers do not restart per epic). File name: `T007-short-slug.md`.
- **Status**: `todo` → `in-progress` → `review` → `done`. Also `blocked` (say on what) and
  `dropped` (say why). Update the ticket file *and* the tracker table below together.
- **Dependencies**: list ticket IDs in `Depends on`. A ticket is not started before its
  dependencies are `done`.
- **Verification is two-sided** wherever it applies: an automated test in `tests/`, and a
  Rerun check describing what we should see in the viewer.
- **Rerun conventions** (set up in the Rerun scaffolding ticket): one timeline `clip_time`
  in seconds; entity paths under `world/` (`world/ego`, `world/obstacles/<track_id>`,
  `world/reference/<source>`, …).
- **Evidence over assumption**: claims about the dataset cite the NVIDIA docs or a data
  check, recorded in the ticket's notes.
- **Closing a ticket**: tick every acceptance box, fill in "Outcome", set status `done`,
  update the tracker row, and reference the ticket ID in the commit message.

## Tracker

| ID | Type | Title | Epic | Status | Depends on |
|---|---|---|---|---|---|
| E01 | Epic | Raw data access layer | — | in-progress | none |
| T001 | Decision | Data scope for phase 1 | E01 | done | none |
| T002 | Task | General on-request feature fetcher | E01 | done | T001 |
| T003 | Task | Clip catalog: browse and select clips without downloading | E01 | done | T002 |
| T004 | Spike | `egomotion` vs `egomotion.offline` | E01 | done | T002 |
| E02 | Epic | Scene building | — | in-progress | E01 |
| T005 | Spike | Lidar format: columns, frame, timing, size | E02 | done | T002 |
| T006 | Spike | Is the rig origin the rear-axle midpoint? | E02 | done | T002 |
| T007 | Task | Scene builder: grid, ego, objects, frames, derived motion | E02 | done | T002, T006 |
| T008 | Task | Lidar observability and `in_scene` | E02 | done | T005, T007 |
| T009 | Spike | Derived ego motion vs online egomotion | E02 | done | T007 |
| T010 | Task | Stream a scene to Rerun | E02 | done | T007 |
| E03 | Epic | Horizon replay | — | in-progress | E02 |
| T011 | Task | Reference format + recorded-path reference | E03 | done | T007 |
| T012 | Task | Alpamayo trajectory import | E03 | done | T011 |
| T013 | Task | Horizon config + baseline H solver | E03 | done | T011 |
| T014 | Task | Horizon runner: one H per plan | E03 | done | T008, T012, T013 |
| T015 | Task | Contact validation against the labelled future | E03 | todo | T035, T036, T037 |
| T016 | Experiment | Horizon usefulness and nominal contact experiment | E03 | todo | T015, T019, T035 |
| T017 | Task | Inspect occupancy envelopes, horizons and contact in Rerun | E03 | todo | T010, T015, T031, T035 |
| T018 | Decision | What the truth check validates | E03 | done | none |
| T019 | Experiment | Measure full-body object-envelope coverage | E03 | done | T029, T031, T032 |
| T020 | Bug | Duplicate check is too strict for distant objects | E02 | done | T007 |
| T021 | Task | Causal lidar observability | E02 | done | T008, T009 |
| T022 | Task | Ego speed and acceleration in the viewer | E02 | done | T010 |
| T023 | Decision | What H means: once per plan on receipt, checked against the true future | E03 | done | T011 |
| T024 | Spike | A revised derivation of H | E03 | done | T009, T013, T014, T023 |
| T025 | Spike | Tracker (pure-pursuit) models for the ego tube and other drivers | E03 | done | T024 |
| T026 | Task | Report from first principles (docs/report) | E03 | done | T024, T025 |
| T027 | Task | Lean proofs of the report's mathematics (verification/) | E03 | done | T026 |
| T028 | Task | The ego's tracking tube, derived (closed loop); formal report | E03 | done | T027 |
| E04 | Epic | Object-envelope coverage | — | in-progress | T024, T025, T028 |
| T029 | Decision | Object-envelope validation protocol | E04 | done | T024, T025, T028 |
| T030 | Task | Package the shared object occupancy models | E04 | done | T029 |
| T031 | Task | Evaluate future body containment in object envelopes | E04 | done | T030 |
| T032 | Task | Attribute coverage failures to manoeuvres and data conditions | E04 | done | T031 |
| T033 | Decision | Review object-model coverage and applicability | E04 | done | T019 |
| T048 | Experiment | Audit snapshot uncertainty and slow-motion failures | E04 | in-progress | T033 |
| T049 | Task | Revise object occupancy and observable applicability | E04 | in-progress | T048 |
| T050 | Experiment | Evaluate the frozen revision and review applicability | E04 | todo | T049 |
| E05 | Epic | Contact validation | — | todo | T014, T030 |
| T034 | Task | Establish contact geometry and interval coverage | E05 | todo | T030 |
| T035 | Task | Integrate revised contact horizons into the runner | E05 | todo | T014, T030, T034 |
| T036 | Task | Replay labelled future contact along a reference | E05 | todo | T034 |
| T037 | Task | Join contact outcomes with horizons and prediction evidence | E05 | todo | T031, T035, T036 |
| T038 | Decision | Review contact validity and remaining model failures | E05 | todo | T016, T017, T033 |
| E06 | Epic | Runpod Alpamayo experiment | — | todo | T029 |
| T039 | Task | Define the Runpod clip and snapshot experiment manifest | E06 | todo | T029 |
| T040 | Task | Prepare a reproducible Alpamayo runtime on Runpod | E06 | todo | T039 |
| T041 | Task | Generate resumable Alpamayo trajectories at clip snapshots | E06 | todo | T040 |
| T042 | Task | Transfer Runpod outputs and verify reference alignment | E06 | todo | T041 |
| T043 | Experiment | Validate envelopes and contact horizons on Alpamayo plans | E06 | todo | T033, T038, T042 |
| E07 | Epic | Controller and serving readiness | — | todo | T028, T035, T039 |
| T044 | Decision | Specify snapshot age, receipt time and plan handoff | E07 | todo | T035, T039 |
| T045 | Task | Validate the ego tube with the intended controller and longitudinal model | E07 | todo | T028, T033 |
| T046 | Experiment | Evaluate queue deadlines and fast safety-layer timing | E07 | todo | T043, T044 |
| T047 | Decision | Review evidence for the next system-building milestone | E07 | todo | T033, T038, T043, T045, T046 |
