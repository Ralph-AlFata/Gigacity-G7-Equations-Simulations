# Validation and Alpamayo experiment roadmap

Updated 2 December 2026.

## Current evidence

The repository has baseline and revised horizon experiments on five PhysicalAI-AV clips, recorded-path references, an Alpamayo importer, and a simulated closed-loop ego tube. These results establish computed horizon lengths and sensitivity to assumptions. The first object-envelope development evaluation is complete and rejects unrestricted model adoption. Its [findings](../docs/validation/object_coverage_findings.md) motivate T048–T050. The [revision experiments](../docs/validation/object_revision_research.md) reduce complete two-second failures to 0.096% on development data and 0.129% in a past-raw-velocity sensitivity. Fully causal state semantics and independent evaluation remain open. Contact-before-H evaluation remains an immediate research priority.

The heading-line vehicle model uses an RSS-inspired lateral response. The turning envelope is implemented through the physical comparison. A lane-map sensitivity run sets heading error to zero along the observed direction. Candidate intersection routes require future model work.

## Milestones

| Order | Milestone | Evidence delivered | Tickets |
|---|---|---|---|
| 1 | [E04 object-envelope coverage](E04-object-envelope-validation/README.md) | Do labelled future bodies remain in their predicted regions, and in which scenarios? | T029–T033, T048–T050 and existing T019 |
| 2 | [E05 contact validation](E05-contact-validation/README.md) | Does a nominal plan contact an object before H, and why? | T034–T038 and existing T015–T017 |
| 3 | [E06 Runpod Alpamayo experiment](E06-alpamayo-runpod/README.md) | How do those algorithms perform on model-generated plans from clip snapshots? | T039–T043 |
| 4 | [E07 controller and serving readiness](E07-system-readiness/README.md) | Can an aged received plan be executed and replaced in time under tested controller assumptions? | T044–T047 |

## Starting sequence

1. T029 froze the protocol and T019 completed the initial development comparison. T033 records revision before adoption.
2. T030–T032 now supply the shared occupancy models, coverage evaluator and inspection tools. T048 diagnoses early/slow-motion failures, T049 freezes a revision and T050 evaluates it on reserved clips.
3. From the same model interface, build interval-covered contact geometry in T034. T035 and T036 can then advance together, followed by T037, T015, T016 and T017.
4. Record contact evidence in T038. A satisfactory research decision states its applicability and the evidence still needed on generated plans.
5. Plan the Runpod cohort in T039 after the protocol exists. Environment and batch preparation can advance while offline validation runs. The generated-plan evaluation T043 uses the reviewed envelope/contact machinery.
6. Specify real plan age and activation in T044, then evaluate controller tracking and shared-server timing through E07.

## Experimental design

- Use the existing five clips for development and regression. Select a disjoint evaluation cohort and group by drive where metadata supports it.
- Preserve both raw and quality-filtered denominators. Count missing velocity, follower exclusions, unobserved tracks, new tracks and unsupported truth explicitly.
- Measure full-body envelope containment independently of the ego plan. Measure nominal ego contact against every labelled object separately.
- Save first-failure times, spatial excess, contact brackets, slack, censoring, model/configuration hashes and case identities.
- Keep origins, tracks, clips and samples linked. Consecutive snapshots and repeated model samples cannot supply independent safety trials.
- Agree a justified acceptance target in T029 before confirmatory evaluation. Retain negative and inconclusive outcomes.
- An observed failure may motivate a structural change. Freeze each revision before evaluating it on held-out data and record prior exposure to that data.

## Runpod experiment flow

The later implementation will read a pinned experiment manifest, download eligible clips, load Alpamayo once, and generate all requested samples at specified instants. Checksummed raw outputs are imported through the existing reference interface. The same coverage evaluator, revised horizon solver and contact replay then produce linked result tables.

Every run records model/code revisions, camera names, motion source, history cutoff, snapshot clock, seeds, sample count, environment, generation timing and completion/failure accounting. Download, inference and import are restartable stages.

The first generated-plan evaluation is anchored at the input snapshot. Surrounding actors replay their original labelled trajectories. T044 specifies receipt and activation semantics for later serving experiments. T045 addresses ego tracking. A future interactive simulation can address actors reacting to a changed ego trajectory.

## Repository consolidation

- Integrate the completed T014 runner and T024 derivation/prototype together with T025–T028 and the vehicle-prediction report clarification.
- Preserve historical experiments and their interpretation. Merge completion is separate from validation of their assumptions.
- Keep the existing T015, T016, T017 and T019 IDs and paths, replacing their baseline-only specifications with the milestones above.
- Retain historical feature branches for traceability. The standalone T008 guide branch has been superseded by the expanded guide already on main.

## Workflow after planning

Use a feature branch for each implementation ticket. Record effective commands and artifact paths in its Outcome when the work is performed. Keep the global tracker, epic table and ticket status aligned. Run focused regression tests for changed behaviour and inspect the designated failure cases. Research review tickets decide which assumptions the evidence supports.
