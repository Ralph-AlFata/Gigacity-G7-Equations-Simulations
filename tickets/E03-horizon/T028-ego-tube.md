# T028 — The ego's tracking tube, derived (closed loop), and the report without exercises

**Type:** Task
**Epic:** E03
**Status:** review
**Depends on:** T027 (branch stacked on `feature/T-027-lean-proofs`)

## Goal
Ralph, 2026-11-25:
- Replace the assumed ego tube with one derived offline from a closed-loop model. Keep it modular, because the
  real controller is not known yet. No tyre slip: urban driving.
- Include the full derivation in the report.
- Remove the report's exercises: a formal report, with every derivation in the text.

## Inputs → Outputs
- `horizon_pipeline/horizon/tube.py`:
  - modules `PurePursuit`, `Steering` and `Disturbances`;
  - `TubeModel`: exact ZOH discretisation, the zonotope tube along the plan's speed profile, and
    frozen-speed invariant gains;
  - `PlanPath` and `plan_curvature_input`: the plan's geometry from its positions, and its known curvature
    input.
- `tests/test_tube.py`: 10 tests. The bound contains every admissible trajectory and is attained; band-limited
  noise; instability detection; the circle.
- `scripts/t028_ego_tube.py`: offline gains, validation against the nonlinear bicycle, H_c with the tube and its
  variants. Results in `results/t028-tube/` (run.log, run_horizon.log, run_variants.log). About 10 minutes in total.
- Report: Section 5 rewritten (Theorem 5.2, tracking tube); all 25 exercises turned into in-text derivations;
  Appendix D removed; results, decisions (D6–D8), notation, parameters and code map updated.
- `verification/Verification/Tube.lean`: the zonotope step and the attained extent (Theorem 5.2). Lean
  references moved from exercise numbers to the new lemma and equation numbers.

## Specification (summary; full derivation in report §5.5)
- **Model:** kinematic bicycle, linearised in the path's Frenet frame: ė = v e_θ, ė_θ = v κ̃.
- **Actuator:** delay T_d and lag T_a: T_a κ̃̇ = −κ̃ + u(t − T_d) − κ_ref − T_a κ̇_ref + w_a.
- **Controller:** linear feedback on the measured errors plus feed-forward. Stand-in: pure pursuit, with sourced
  lookahead schedules.
- **The plan's shape** enters as a known input, w_ref (computed at receipt).
- **Path frame:** heading and curvature come from the plan's *positions* (local tricube-weighted quadratic fit),
  not its yaw. The recorded yaw differs from the direction of travel by up to 0.9° (p95), which would otherwise act
  as a curvature error.
- **Disturbances:**
  - localisation 0.29 m / 0.50° (Reid et al. 2019, local roads, alert limits);
  - actuation 0.0019 m⁻¹ (Simpore et al. 2026, HELLA, Toyota ratio);
  - the noise model, white or band-limited, is an assumption (D7).
- **Tube:** exact for the linear model along the varying speed (a zonotope); 3–4 ms per plan.
- **Validation:** the nonlinear bicycle stays inside on about 99 % of plans; at worst it exceeds by 0.027 m /
  0.014 rad. That is covered by a linearisation margin of 0.03 m / 0.015 rad.
- **Along-track:** still the constant 0.2 m (D8).

## Acceptance criteria
- [x] Unit tests pass (184 in the suite).
- [x] Nonlinear validation on all plans; margin stated.
- [x] Report compiles, with no exercises, no undefined references, ASCII source.
- [x] Lean builds; 22 audited theorems on the standard axioms only; no `sorry`.

## Outcome
- **Median H_c (all plans), default tube** (pure pursuit k = 1.0 s, Xu steering, white noise at Reid's bounds):
  1.00 s. Compare 1.25 s with T024's constant 0.389 m, and 1.60 s with no tube.
- **Urban plans:** 0.75 s.
- **What recovers 0.15–0.2 s of median:** a drifting (band-limited) localisation error, or Reid's 95 % bounds.
- **Stability:** a short lookahead with delay (k = 0.46 s) is unstable; the offline table flags it.
