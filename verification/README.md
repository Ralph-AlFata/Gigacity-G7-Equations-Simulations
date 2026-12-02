# Verification: Lean proofs of the report's mathematics (T027)

Machine-checked proofs, in Lean 4 with Mathlib, of the lemmas, propositions and numerical
checkpoints in `docs/report/system_report.pdf` (T026).

```sh
cd verification
lake exe cache get        # once: Mathlib's prebuilt files (~5 GB, in .lake/, git-ignored)
lake build                # checks every proof (about a minute after the cache)
lake env lean Verification/Audit.lean   # the axioms each main theorem uses
```

Toolchain: `elan` (installed in `~/.elan`), Lean `v4.37.0-rc1`, Mathlib `v4.37.0-rc1`.
The plane is modelled as `ℂ` (Euclidean norm; rotation by `φ` is multiplication by `e^{iφ}`).

**Trust.** `Audit.lean` shows that every main theorem depends only on Lean's three standard axioms
(`propext`, `Classical.choice`, `Quot.sound`). There is no `sorry`. What a theorem proves is exactly its
statement: read the statement, not the name.

## What is proved

| Report | Lean (`Horizon.`…) | File |
|---|---|---|
| Lemma 4.1 (chord identity; rotation moves a point by `2|sin(φ/2)|‖r‖`) | `chord`, `rotate_moves` | Plane |
| Lemma 4.2 (inflated sets: margins add) | `inflate_meet_iff`, `inflate_disjoint_iff` | Sets |
| Prop. 6.5 (pedestrian: missing either disk misses both) | `miss_inter_of_miss_either` | Sets |
| Lemma 5.1 (ego body under tracking error, isotropic form) | `ego_body` | Ego |
| Eq. (6) and §5.3 (velocity mismatch; baseline allowance `ρ₀ + q̄τ`) | `velocity_mismatch`, `open_loop`, `baseline_allowance` | Ego |
| **Theorem 5.2 (tracking tube): zonotope step, bound, attained** | `zonotope_step`, `zonotope_abs_le`, `zonotope_extent`, `zonotope_extent_attained` | Tube |
| Eq. (9) (pure-pursuit curvature `2 sin α / L`) | `pp_circle` | PurePursuit |
| Eqs. (11)–(12) (solution of `e'' + (2/L)e' + (2/L²)e = 0`, overshoot, peak) | `pp_solution`, `pp_overshoot`, `pp_peak` | PurePursuit |
| Lemma 6.1 (baseline object bound `εp + εvτ + aτ²/2`) | `object_taylor` | Objects |
| Eq. (17) (stopping distance `u²/2b`) | `stopping_distance` | Objects |
| Prop. 6.4, projection step (`cos ε S⁻ − D sin ε ≤ Re ≤ S⁺ + D sin ε`, `|Im| ≤ sin ε S⁺ + D`) | `lane_projection` | Objects |
| Lemma 6.3 (curvature cap `κS²/2`; `(1−cos κS)/κ` while `κS ≤ π/2`) | `curvature_cap`, `curvature_cap_tight` | Objects |
| Def. 7.2 and Thm. 7.3 (`H_c` and its guarantee) | `Hc`, `hc_guarantee` | Horizon |
| Prop. 7.4 (car following: clear before `τs`, contact at `τs`) | `following_clear`, `following_contact`, `Sminus_eq_integral` | Horizon |
| Lemma 9.1 (rule of three) | `rule_of_three` | Stats |
| Numbers: `R_F` 3.790 (Eq. 4), `r_k` 2.14 and 6.43 m (Eq. 20), `q̄` 0.80 and 5.3 m (§5.3), `ρ` 0.389, `w'` 0.981, 0.6125 (Eq. 17), 0.5 (Eq. 18), `Λ(0)` 1.381 and `Λ(1)` 2.093 (Eq. 19), E1 `H_c ∈ [1.02, 1.03]` (Eq. 21), E2 0.981 (Prop. 7.4) and 0.481 (Eq. 22) | `Checkpoints.*` | Checkpoints |

## What the proofs found
- **Lemma 6.3 (then Exercise 17) was wrong as stated.** The tighter curvature cap `(1 − cos κS)/κ` holds only while
  `κS ≤ π/2`, not up to `π`. Beyond `π/2`, a path that turns a quarter circle and then drives straight
  sideways overtakes the circle. The report is corrected. The bound the code uses, `κS²/2`, holds for every `S`.
- Everything else checked as stated, with these explicit side conditions:
  - Lemma 5.1: `e ≤ π`;
  - velocity mismatch: `v_ref ≥ 0`;
  - Prop. 6.2: `ε ≤ π/2` and `S⁻ ≥ 0`;
  - car following: `0 ≤ v_f⁻ ≤ v_e`, `v_e > 0`, and the lead stopped by `τs`.

## What is not proved
- **Modelling steps.** That the kinematic bicycle describes a car (no slip: urban driving), the small-angle
  linearisation of pure pursuit, and that the assumptions about other road users hold. Those are what the safety
  check (T015) must test.
- **Lemma 4.1 is in pointwise form.** The report's `dist(A, B)` version also needs compactness for the
  minimum to exist.
- **Not formalised:**
  - the separating-axis test;
  - the linearisation of the tracking error (Eq. (7)) and the exact discretisation: modelling steps, checked against the
    nonlinear bicycle in `scripts/t028_ego_tube.py` and by the unit tests in `tests/test_tube.py`;
  - the rotation envelope (Lemma 4.2), whose numbers are checked;
  - Proposition 6.2 beyond its projection step (the remaining terms add the box half-sizes and `ε_p`
    by the triangle inequality);
  - the turning-vehicle region;
  - that the pure-pursuit peak at `π/4` is the global maximum (only that it is stationary);
  - grid discretisation.
- **Not the code.** Nothing here checks that the Python implements these formulas.
