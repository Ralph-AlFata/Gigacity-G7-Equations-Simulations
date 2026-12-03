# Reducing object-envelope failures

## Research plan

The development experiment compares two repairs to the turning rectangle and a Cartesian acceleration envelope. Configuration is frozen in `configs/object_coverage_revision_v1.json` before the coverage sweep. It reuses the five development clips, all original origin exclusions, full-body containment and truth-censoring rules. The 20 reserved clips remain available for subsequent evaluation.

The primary comparison is joint containment through two seconds, with region area reported alongside failures. We also retain every original horizon through 6.4 seconds, per-clip outcomes and the previously reviewed counterexamples. Selection on these development outcomes requires subsequent independent evaluation.

## Research basis

SPOT propagates sets of possible initial states under bounded dynamics, including measurement uncertainty and road constraints. This motivates using both components of initial velocity and explicit uncertainty sets. Our experiment implements a simple acceleration abstraction using the existing disk machinery. Road-constrained SPOT prediction would require an additional map interface. [Koschi and Althoff, SPOT](https://archive.air.in.tum.de/2018/Main/Publications/Koschi2017a.pdf)

Reachability calibration combines learned prediction, uncertainty calibration and dynamical reachability. Its results motivate measuring region size jointly with miscoverage. Calibrated probabilistic claims would require a defined calibration stream and dependence assumptions. The current sweep measures development outcomes under investigator-selected parameters. [Muthali et al., Multi-Agent Reachability Calibration](https://arxiv.org/html/2304.00432v2)

Adaptive conformal motion planning updates multistep uncertainty using delayed observations. This is a possible later layer once a real prediction and observation stream is available. It cannot supply an immediate independent validation claim from the existing development clips. [Dixit et al., Adaptive Conformal Prediction](https://arxiv.org/abs/2212.00278)

## Candidate definitions

`lateral_turn` retains the foreseeable turning envelope and adds `abs(v_lateral) * t` to its lateral half-width. This isolates the effect of the previously discarded measured lateral velocity.

`state_turn` also expands the lower longitudinal boundary by `eps_v * t + 0.5 * reverse_time²`, with `reverse_time = max(0, t - max(abs(v_longitudinal) - eps_v, 0)/10)`. The additional reverse acceleration is 1 m/s². These are development allowances. They retain every state in the original envelope, and their parameters require empirical scrutiny.

`acceleration_ball` predicts a center at `p_hat + v_hat * t` and a radius `half_diagonal + eps_p + eps_v*t + 0.5*a*t²`. It intersects this disk with a second disk centered at the origin with radius `half_diagonal + eps_p + 50*t`. Both measured velocity components enter the prediction. The norm of Cartesian acceleration is bounded by `a`, the norm of initial velocity error by `eps_v`, and center position error by `eps_p`. These imply containment by integrating acceleration twice and applying the triangle inequality. The initial half-diagonal contains all body orientations if future dimensions remain within that radius.

The acceleration ball permits immediate turns, signed motion and reversal. It uses no route intent. Its acceleration norm includes braking and centripetal acceleration. A 3.5 m/s² value is a restrictive development hypothesis, especially during hard braking. We test 3.5, 5 and 10 m/s². At 3.5 we test velocity uncertainty 0.5, 1 and 2 m/s, and at 5 we also test 1 m/s. Position uncertainty remains 0.3 m. Constant dimensions, speed and error bounds remain assumptions.

Disk area reported by the existing evaluator is an upper bound on the intersection area. At two seconds the speed disk usually contains the acceleration disk, making that value exact. The collision API retains its existing conservative disk-intersection test.

## Snapshot audit

`python -m horizon_pipeline.validation.snapshot_audit --out results/t048-snapshot-audit-v2` records the original timestamps and past-only raw secant velocities over 0.1, 0.3, 0.5 and 1 seconds. Every eligible vehicle origin lies between raw sightings. Scene-grid state estimation therefore uses a later raw sighting even though differentiation uses past grid ticks. Offline labels and ego poses remain reconstructed inputs.

All 58,883 vehicle origins were audited. A raw 0.1-second secant is available at 58,555 origins. Its velocity difference from the scene estimate has median 0.036 m/s and 99th percentile 0.904 m/s. The corresponding extrapolated center difference has median 0.0027 m and 99th percentile 0.082 m. These differences quantify estimator sensitivity. They do not identify independent perception error.

The first command attempt used a nonexistent object timestamp column and produced no evidence. The corrected audit obtains the timestamp from the ego grid. The successful output is `results/t048-snapshot-audit-v2`.

## Completed development comparison

The first sweep ran at commit `f388f63`. The uncertainty follow-up ran at `8c2f97d`. Ten new parameter/model variants were compared with the three historical baselines. The later two variants were chosen after inspecting the first three development clips and the timestamp audit. Every resulting rate is a development result.

All rows below use the same 42,888 complete two-second vehicle windows. Median area uses all 58,883 eligible vehicle origins. Disk areas are upper bounds on intersection area.

| Model | Failed windows | Failure rate | Median area at 2 s |
|---|---:|---:|---:|
| Heading-line foreseeable | 4,563 | 10.639% | 59.0 m² |
| Original foreseeable turning | 432 | 1.007% | 321.0 m² |
| Physical turning | 277 | 0.646% | 546.8 m² |
| Turning plus measured lateral velocity | 399 | 0.930% | 328.3 m² |
| State-aware turning, original uncertainty | 88 | 0.205% | 392.2 m² |
| State-aware turning, velocity uncertainty 1 m/s | 41 | 0.096% | 481.5 m² |
| State-aware turning, position 0.5 m and velocity 1 m/s | 29 | 0.068% | 499.2 m² |
| Acceleration disk, 3.5 m/s², velocity 0.5 m/s | 328 | 0.765% | 344.0 m² |
| Acceleration disk, 5 m/s², velocity 0.5 m/s | 163 | 0.380% | 569.5 m² |
| Acceleration disk, 10 m/s², velocity 0.5 m/s | 35 | 0.082% | 1,729.6 m² |
| Acceleration disk, 3.5 m/s², velocity 1 m/s | 172 | 0.401% | 412.8 m² |
| Acceleration disk, 5 m/s², velocity 1 m/s | 94 | 0.219% | 657.2 m² |
| Acceleration disk, 3.5 m/s², velocity 2 m/s | 57 | 0.133% | 569.5 m² |

The selected provisional candidate is `state_turn_v1`, with position uncertainty 0.3 m, velocity uncertainty 1 m/s and heading uncertainty 0.05 rad. Its configuration is frozen in `configs/object_coverage_candidate_v1.json`. It reduces complete-window failures by 85.2% relative to physical turning and reduces median area by 11.9%. Relative to the original foreseeable turning model, failures fall by 90.5%, while area increases by 50.0%.

The candidate resolves 239 of the physical model's 277 failed complete windows. It introduces three failures among windows that physical turning contained. The two envelopes have different bounds, so they require individual applicability assessment.

There are still 160 known failed candidate windows when incomplete truth windows are included, and 15,876 unknown outcomes. These supply a lower failure fraction of 0.272% across all eligible origins. Independent encounter-level confidence remains unavailable. The exploratory five-clip bootstrap does not establish a deployment rate.

![Development coverage and region-size comparison](evidence/object_revision_tradeoff.png)

## Planning utility changes the selection

The same 1,005 recorded plans were rerun using T028's default ego tube, the existing 0.05-second nominal contact grid and A2 follower exclusion. State uncertainty parameters also affect nonvehicle predictions in these horizon experiments. These are recorded-reference planning-utility measurements. Contact-before-horizon validation remains E05 work.

| Model | Median H_c | Mean H_c | H_c = 0 | H_c below 2 s |
|---|---:|---:|---:|---:|
| Heading-line foreseeable | 0.95 s | 1.212 s | 4.28% | 75.82% |
| Original foreseeable turning | 0.70 s | 0.891 s | 4.18% | 91.74% |
| Physical turning | 0.55 s | 0.730 s | 5.17% | 98.61% |
| State-aware, original uncertainty | 0.70 s | 0.866 s | 4.48% | 96.42% |
| Selected state-aware, velocity 1 m/s | 0.60 s | 0.803 s | 5.07% | 96.82% |
| State-aware, position 0.5 m and velocity 1 m/s | 0.55 s | 0.763 s | 15.82% | 96.92% |
| Acceleration disk, 3.5 m/s² | 0.75 s | 1.077 s | 26.27% | 80.90% |
| Acceleration disk, 10 m/s² | 0.55 s | 0.734 s | 26.37% | 89.95% |

The larger position-error variant has the smallest failure count among the tested state-aware variants, but triples the zero-horizon fraction. The circular body's initial footprint also causes many immediate contacts. The selected rectangle preserves the lower initial-contact rate and improves coverage substantially. Its short horizons still leave a serious limitation for a system expecting a two-second inference budget.

## Raw-velocity sensitivity on identical origins

Only velocity is replaced in this experiment. Position, box orientation, size, visibility and truth retain the original scene representation. The raw estimator uses earlier object sightings in offline world coordinates. This experiment quantifies sensitivity to object-sighting timing. Fully causal state construction remains outstanding.

| Model and raw history | Matched complete windows | Scene-velocity failures | Raw-velocity failures |
|---|---:|---:|---:|
| State-aware original errors, at least 0.1 s | 42,673 | 85 | 109 |
| State-aware original errors, at least 0.5 s | 40,830 | 70 | 161 |
| Disk 3.5 / velocity 0.5, at least 0.1 s | 42,673 | 316 | 426 |
| Disk 3.5 / velocity 0.5, at least 0.5 s | 40,830 | 262 | 488 |
| Disk 5 / velocity 1, at least 0.1 s | 42,673 | 89 | 138 |
| Disk 5 / velocity 1, at least 0.5 s | 40,830 | 67 | 170 |
| Selected state-aware, at least 0.1 s | 42,673 | 38 | 55 |
| State-aware position 0.5 / velocity 1, at least 0.1 s | 42,673 | 27 | 46 |

The selected candidate's raw-velocity rate is 0.129%. Its 210 known failures include supported violations in incomplete windows. There are 15,727 unknown windows. The short estimator lacks sufficient history for 328 eligible vehicle origins, and the long estimator lacks history for 2,996. The runner retains explicit missing-raw-velocity accounting. Every comparison above restricts both methods to identical origins.

Longer windows generally worsen these measurements. Estimator lag, raw-label variability and real acceleration remain competing explanations. Treating the difference between two reconstructed estimates as a certified error bound would require independent evidence. The chosen 1 m/s uncertainty is a development sensitivity parameter.

## Case outcomes and remaining failure mechanisms

The saved case manifest is unchanged, preserving the original counterexamples.

| Case | Selected candidate outcome | Interpretation |
|---|---|---|
| b789fab8, track 20, tick 16 | Contained through 6.4 s | Confirmed intersection turn is covered |
| b4d979af, track 9, tick 50 | Contained through 6.4 s | Lateral and signed-motion allowances repair this counterexample |
| b789fab8, track 69, tick 81 | Failure, 4.93 m maximum excess through 2 s | Very low scene velocity and rapid subsequent displacement remain unresolved |
| 23958e60, track 16, tick 38 | Contained through 6.4 s | Adjacent-lane pass remains covered |
| 23958e60, track 18, tick 44 | Contained through 6.4 s | Lateral-shift candidate remains covered |
| ca823746, track 10, tick 94 | Contained through available 6.4 s | Merging candidate remains covered |

At b789fab8/69/81, the scene velocity is 0.143 m/s while the past raw secant has components approximately (2.38, 0.36) m/s. The latest raw sighting is 36 ms old. At b4d979af/9/50, the raw and scene velocity vectors differ by 4.20 m/s. These examples show strong dependence on how the labelled positions are differentiated. Camera occlusion and offline reconstruction prevent a definitive split between physical motion and annotation error.

The candidate's 41 complete-window failures involve 16 tracks across all five clips. Twenty-six failures first appear within 0.5 s and five start below 0.5 m/s. The largest complete-window residual is 6.17 m at b4d979af/667/64, first failing at 0.1 s. Residual errors can therefore be substantial despite the lower aggregate rate. Unsupported future samples are retained as unknown, with supported failures counted wherever available.

The next estimator work should account for uncertain signed velocity, finite-difference noise and measurement age using only the raw prefix. A history-conditioned uncertainty set is a candidate for further study. Its bounds need a defined calibration protocol. A confirmed ongoing cut-in failure and independent perception-error measurements remain exposure gaps.

## Decision and next experiments

Carry `state_turn_v1` forward as the provisional development candidate. Keep the original models and all ablations reproducible. The new method permits immediate turning and explicitly accounts for measured lateral motion and uncertain signed motion. It has no explicit map route predictor.

Before a system-validity claim, finish raw-prefix construction of position, velocity, orientation and dimensions, then evaluate the frozen candidate on the reserved clips with an exposure ledger. Contact validation should measure whether a reported horizon ever extends past labelled contact. Route-aware unions of feasible lanes and turns are the next literature-supported way to investigate tighter regions. Their use requires actual map geometry and checks of route coverage.

The 20 reserved clips were left unexposed during this development search. T048 remains in progress for raw-label truth comparison and fully causal state semantics. T049 remains in progress for the resulting applicability assessment. T050 and E05 remain pending. The scope completed here is research, implementation and development testing of failure-reduction alternatives.

## Reproduction and artifacts

Run from the repository root with the existing local environment.

```sh
.venv/bin/python -m horizon_pipeline.validation.snapshot_audit --out results/t048-snapshot-audit-v2
.venv/bin/python -m horizon_pipeline.validation.run_coverage --protocol configs/object_coverage_revision_v1.json --out results/t049-revision-v1
.venv/bin/python -m horizon_pipeline.validation.run_coverage --protocol configs/object_coverage_raw_velocity_short_v1.json --out results/t049-raw-short-v1
.venv/bin/python -m horizon_pipeline.validation.run_coverage --protocol configs/object_coverage_raw_velocity_long_v1.json --out results/t049-raw-long-v1
.venv/bin/python -m horizon_pipeline.validation.run_coverage --protocol configs/object_coverage_state_uncertainty_v1.json --out results/t049-state-uncertainty-v1
.venv/bin/python -m horizon_pipeline.validation.run_coverage --protocol configs/object_coverage_state_raw_short_v1.json --out results/t049-state-raw-short-v1
.venv/bin/python -m scripts.t049_revision_horizons --out results/t049-horizons-v1
.venv/bin/python -m scripts.t049_compare_results --out results/t049-comparison-v2
```

Each command requires a fresh output directory. The velocity sensitivity configurations refer to the preceding audit directory. Local per-offset records, configurations, input hashes and case figures are preserved in the listed result directories. Compact tracked evidence is in `docs/validation/evidence/object_revision_v1.json`. Audit records verify every output hash and independently reconstruct all window outcomes from saved per-offset measurements. The five new coverage runs contain 80,056,730 offset records and 8,621,494 origin/horizon outcomes. The historical three configurations retain their original hashes.

The inspection exporter now reconstructs named variants and raw-velocity sensitivities and renders rectangle and disk regions in PNG and Rerun recordings. Scientific plots and selected case figures were visually inspected. The updated LaTeX report includes the principal results and remaining limitations in Section 10.2.

The final full Python suite passes 231 tests. A focused regression rerun also passes after preserving the stopped-yield option in the new rectangle variants. No Lean verification was run. The report PDF builds successfully, and its new section and table were inspected after rendering.
