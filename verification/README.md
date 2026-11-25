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
| Ex. 3 chord identity; rotation moves a point by `2|sin(φ/2)|‖r‖` | `chord`, `rotate_moves` | Plane |
| Lemma 4.1 (inflated sets: margins add), Ex. 4 | `inflate_meet_iff`, `inflate_disjoint_iff` | Sets |
| Ex. 20 (pedestrian: missing either disk misses both) | `miss_inter_of_miss_either` | Sets |
| Lemma 5.1 (ego body under tracking error) | `ego_body` | Ego |
| Ex. 9 (velocity mismatch; baseline allowance `ρ₀ + q̄τ`) | `velocity_mismatch`, `open_loop`, `baseline_allowance` | Ego |
| Ex. 11 (pure-pursuit curvature `2 sin α / L`) | `pp_circle` | PurePursuit |
| Ex. 13 (solution of `e'' + (2/L)e' + (2/L²)e = 0`, overshoot, peak) | `pp_solution`, `pp_overshoot`, `pp_peak` | PurePursuit |
| Ex. 14 (baseline object bound `εp + εvτ + aτ²/2`) | `object_taylor` | Objects |
| Ex. 15 (stopping distance `u²/2b`) | `stopping_distance` | Objects |
| Prop. 6.2, projection step (`cos ε S⁻ − D sin ε ≤ Re ≤ S⁺ + D sin ε`, `|Im| ≤ sin ε S⁺ + D`) | `lane_projection` | Objects |
| Ex. 17 (curvature cap `κS²/2`; `(1−cos κS)/κ` while `κS ≤ π/2`) | `curvature_cap`, `curvature_cap_tight` | Objects |
| Def. 7.2 and Thm. 7.3 (`H_c` and its guarantee) | `Hc`, `hc_guarantee` | Horizon |
| Ex. 22 (car following: clear before `τs`, contact at `τs`) | `following_clear`, `following_contact`, `Sminus_eq_integral` | Horizon |
| Ex. 25 (rule of three) | `rule_of_three` | Stats |
| Checkpoints: `R_F` 3.790, `r_k` 2.14, 6.43 m, `q̄` 0.80, `ρ(6.4)` 5.3, `ρ` 0.389, `w'` 0.981, 0.6125, 0.5, `Λ(0)` 1.381, `Λ(1)` 2.093, E1 `H_c ∈ [1.02, 1.03]`, E2 0.981 and 0.481 | `Checkpoints.*` | Checkpoints |

## What the proofs found
- **Exercise 17 was wrong as stated.** The tighter curvature cap `(1 − cos κS)/κ` holds only while
  `κS ≤ π/2`, not up to `π`. Beyond `π/2`, a path that turns a quarter circle and then drives straight
  sideways overtakes the circle. The report is corrected. The bound the code uses, `κS²/2`, holds for every `S`.
- Everything else checked as stated, with these explicit side conditions:
  - Lemma 5.1: `e ≤ π`;
  - velocity mismatch: `v_ref ≥ 0`;
  - Prop. 6.2: `ε ≤ π/2` and `S⁻ ≥ 0`;
  - car following: `0 ≤ v_f⁻ ≤ v_e`, `v_e > 0`, and the lead stopped by `τs`.

## What is not proved
- **Modelling steps.** That the kinematic bicycle describes a car, the small-angle linearisation of pure
  pursuit (Ex. 12), and that the assumptions about other road users hold. Those are what the safety
  check (T015) must test.
- **Lemma 4.1 is in pointwise form.** The report's `dist(A, B)` version also needs compactness for the
  minimum to exist.
- **Not formalised:**
  - the separating-axis test;
  - the rotation envelope (Lemma 4.2), whose numbers are checked;
  - Proposition 6.2 beyond its projection step (the remaining terms add the box half-sizes and `ε_p`
    by the triangle inequality);
  - the turning-vehicle region;
  - that the pure-pursuit peak at `π/4` is the global maximum (only that it is stationary);
  - grid discretisation.
- **Not the code.** Nothing here checks that the Python implements these formulas.
