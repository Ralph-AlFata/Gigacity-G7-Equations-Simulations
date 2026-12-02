# Object-envelope validation findings

The first development experiment rejects unrestricted use of the current heading-line envelope. Turning envelopes improve coverage substantially, with a large increase in occupied area. All three variants retain early failures that require investigation of state estimation and model applicability before adoption.

This is the T019 development result and T033 research decision, recorded on 2 December 2026. The model formulas were frozen before outcome inspection. The 20 reserved evaluation clips remain unexposed. The five development clips and their 10 Hz origins are dependent observations. Drive independence is unknown.

## What was implemented

The T024 occupancy formulas now live in `horizon_pipeline/horizon/occupancy.py`. The existing experiment entry points use that implementation. Extraction parity was checked over 138,030 observed object/model snapshots on all five clips, with agreement within 1e-12 m over 0–6.4 s. The T025 custom envelope injection remains supported.

`validation/coverage.py` compares each labelled future body against its snapshot prediction. `validation/run_coverage.py` streams per-offset data and saves origin accounting, censoring, configuration hashes, input hashes and summaries. `validation/inspect_coverage.py` generates the figures, Rerun recordings and calibrated camera review sheets. `validation/audit_coverage.py` independently reconstructs window outcomes from saved offset rows.

The run contains 77,564 object origin rows. Of these, 69,015 are eligible, 7,779 are unobserved and 770 lack a velocity estimate. There are 58,883 eligible vehicle origins across 813 labelled vehicle tracks. Followers remain in the coverage population, and policy exclusions are separately flagged. All vehicle bodies fit their own initial region. This initial check reuses the same labels as the prediction input, so it cannot establish independent perception error bounds.

The three models are the historical foreseeable heading-line model, the historical physical turning model, and a diagnostic turning model retaining the foreseeable longitudinal and VRU bounds. The diagnostic uses the existing Bosetti lateral-acceleration function. Configurations and hashes are preserved in the evidence file.

## Two-second results

The primary outcome requires containment at every supported 0.1 s sample from the origin through 2 s. Exactly 42,888 vehicle windows have complete truth on that interval.

| Model | Failed complete windows | Failure rate | Known failures across all origins | Unknown windows | Median area at 2 s |
|---|---:|---:|---:|---:|---:|
| Heading-line foreseeable | 4,563 | 10.64% | 6,626 | 13,932 | 59.0 m² |
| Turning with foreseeable bounds | 432 | 1.01% | 935 | 15,492 | 321.0 m² |
| Physical turning | 277 | 0.65% | 648 | 15,624 | 546.8 m² |

Known failures include supported violations in incomplete windows. Unknown windows have no observed violation and insufficient truth to establish success. The total is 58,883 for each model when successes, known failures and unknown windows are added. A model with more observed violations therefore has fewer unknown outcomes on the same missing-truth pattern. The area medians use the same 58,883 origins and include censored windows because prediction itself remains available.

The physical envelope is about 9.3 times larger by the ratio of these medians. Its complete-window failure rate also omits failures occurring in incomplete windows. Its 648 known failures already represent 1.10% of all eligible vehicle origins. The data support a coverage-versus-size comparison and leave confirmatory encounter-level claims unresolved.

Complete-window denominators shrink as the horizon grows. To compare horizon lengths, the figure below holds the cohort fixed to 24,559 windows with complete 6.4 s truth. On that cohort, heading-line failures rise from 5.19% through 1 s to 10.16% through 2 s and 23.40% through 6.4 s. Physical failures reach 0.81% through 2 s and remain at that level. Its early failures persist in the joint-containment metric even when the expanding envelope later contains the body.

![Joint containment on a fixed cohort and envelope area](evidence/coverage-overview.png)

## What the failures show

The heading-line model fails in 57.7% of complete two-second windows tagged retrospectively as left turns, 49.5% of right turns and 28.6% of curves. These tags use future geometry over the available contiguous prefix, up to 6.4 s. They describe the subsequent motion and supply no prediction-time selector. The counts are overlapping origins, so they cannot be interpreted as independent manoeuvre trials.

A real intersection example is clip `b789fab8-41f1-4cf3-b7f8-a8e94939f67d`, track `20`, origin tick `16` at 1.6 s. Its labelled body first leaves the heading-line envelope between sampled offsets 1.3 and 1.4 s. The subsequent right turn reaches 27.07 m maximum excess by 6.4 s. Both turning variants contain this labelled trajectory on the evaluated grid. The camera sheet shows an initially occluded vehicle becoming visible through the intersection. Road topology and intent remain unannotated.

![Intersection turn and its envelope departure](evidence/intersection-turn.png)

The failures also include slow and nearly stationary objects. Among the 4,563 complete heading-line failures through 2 s, 2,512 origins have estimated speed below 0.5 m/s. Across their evaluated windows, 3,590 have a longitudinal departure and 1,125 have a lateral departure, with overlap between these counts. These axis flags examine the full available 6.4 s window and can identify a later cause in addition to the primary two-second failure. Their initial speed median is about 0.43 m/s. Direction selection from a small noisy projected velocity and the prohibition on longitudinal reverse motion deserve investigation. Position jitter, acceleration and label reconstruction can coexist with a mismatch in the motion assumptions.

The physical model's 277 failed complete windows span 81 tracks. Some large departures coincide with rapid changes in backward-derived velocity. In clip `b789fab8`, track `69`, origin tick `81`, the estimate is about 0.14 m/s and the physical model reaches 6.67 m excess within 2 s. The camera review and labelled history support further investigation of the supplied estimate and label motion. They do not independently establish the actual velocity error. In clip `b4d979af`, track `9`, the labelled world position changes direction rapidly while box heading changes little. Its instantaneous lateral velocity at tick `50` is 3.27 m/s, which is inconsistent with a zero-initial-lateral-speed response. Occlusion and label quality make a behavioural interpretation uncertain.

Adding 0.3 m geometric allowance reduces the heading-line two-second complete-window failure rate to 4.99%. The predefined quality sensitivity yields 10.92%. Neither sensitivity removes the main deficiency. The quality flags cover suspected ego labels, large dimension changes, heading flips, class changes and label gaps. They do not identify every label or motion-estimation error. Every raw failure remains in the saved records.

The highway merge candidate in clip `ca823746`, track `10`, origin tick `94`, moves from about 2.14 m right of the ego to 0.99 m right over 3 s. Camera frames show a merging roadway. Its body remains contained through the available window. This is a reviewed merging candidate, with lane identity and precise cut-in timing still unresolved. Clip `23958e60`, track `16`, origin tick `38` supplies an ordinary adjacent-lane passing example with successful containment. The case CSV records both successful and failing cases. A separately confirmed ongoing cut-in failure remains an exposure gap.

## Adoption decision

- **Heading-line foreseeable.** Retain as a reproducible baseline. Reject unrestricted adoption across intersections, curved travel and the current mixture of noisy low-speed states. A future restricted selector would require observable eligibility conditions and an evaluated fallback.
- **Turning with foreseeable bounds.** Retain as a structural comparison and revision candidate. Its 1.01% complete-window development failure rate, missing truth and unresolved estimate errors leave the screening claim unsupported.
- **Physical turning.** Retain as the broad comparison. The wider region contains many turns, while early failures and unknown independent exposure prevent adoption as a validated safety envelope.
- **Initial uncertainty bounds.** The 0.3 m position, 0.5 m/s scalar speed and 0.05 rad heading assumptions remain unvalidated against an independent estimator truth source. Label self-comparison cannot establish them.
- **RSS-inspired response.** Initial lateral state, the origin-started response clock and body rotation need explicit applicability treatment. The current experiment measures the combined configured model and does not isolate every parameter's causal contribution.

The provisional 1%/95% research criterion has no confirmatory result. Twenty additional metadata-selected clips cannot establish the required independent exposure without further grouping information. Development counterexamples already justify revising the unrestricted claim. The reserved cohort should evaluate a frozen revision after the diagnosed issues are addressed.

E04 remains in progress for model revision and independent evaluation. T048 addresses snapshot and low-speed uncertainty, T049 specifies the model revision and observable applicability, and T050 performs the subsequent frozen evaluation. E05 contact geometry can proceed against the shared occupancy interface while retaining these applicability limits.

## Reproduction and evidence

The main run was executed at commit `226f8b7` with a clean working tree. It wrote 13,457,925 offset records and 207,045 object/model origin records. An independent reconstruction matched all 1,449,315 origin/horizon outcomes. Saved artifact hashes also matched. The complete Python suite passed 222 checks after the evaluator was introduced, and focused inspection tests cover PNG/Rerun export and artifact auditing.

```bash
uv sync --dev
.venv/bin/python -m horizon_pipeline.validation.run_coverage --out results/t019-coverage-v1
.venv/bin/python -m horizon_pipeline.validation.audit_coverage results/t019-coverage-v1/object_coverage
MPLCONFIGDIR=/tmp/horizon-mpl .venv/bin/python -m horizon_pipeline.validation.inspect_coverage \
  --run results/t019-coverage-v1/object_coverage \
  --cases docs/validation/object_coverage_cases.csv \
  --out results/t019-coverage-v1/review --cameras
```

The runner requires a fresh output directory and existing offline scenes. Raw licensed clips, full result tables and camera images remain in their established ignored data/result directories. Compact aggregate evidence, configuration hashes, input hashes, audit result and scientific figures are tracked here. Local camera sheets and Rerun recordings are under `results/t019-coverage-v1/camera-inspection/` and `cutin-inspection/`.

The frozen protocol is [object_envelope_protocol.md](object_envelope_protocol.md). Machine-readable results are [evidence/object_coverage_v1.json](evidence/object_coverage_v1.json), and the saved-record audit is [evidence/object_coverage_v1_audit.json](evidence/object_coverage_v1_audit.json). The case manifest is [object_coverage_cases.csv](object_coverage_cases.csv).
