# T027 — Lean proofs of the report's mathematics

**Type:** Task
**Epic:** E03
**Status:** done
**Depends on:** T026

## Goal
Machine-check the mathematics of the report (T026) in Lean 4 with Mathlib (Ralph, 2026-11-25: Lean
proofs only, no code tests; install approved).

## Inputs → Outputs
- Input: `docs/report/system_report.tex`.
- Output: `verification/`, a Lake project. `lake build` checks every proof; `Verification/Audit.lean`
  prints the axioms used. `verification/README.md` maps each theorem to the report.

## Specification
- The plane is `ℂ`. The proofs cover the chord identity, Lemma 4.1, Lemma 5.1, the velocity mismatch
  and open-loop allowance, the baseline object bound, the stopping distance, the projection step of
  Prop. 6.2, both curvature caps, the definition of H_c and its guarantee (Thm. 7.3), car following in
  closed form, the pure-pursuit curvature and error solution (overshoot, peak), and the rule of three.
- All closed-form checkpoints are recomputed: exact rationals, or certified bounds on sin, cos and √.
  This includes E1: H_c ∈ [1.02, 1.03] s.

## Acceptance criteria
- [x] `lake build` succeeds, with no `sorry`.
- [x] Every main theorem depends only on `propext`, `Classical.choice`, `Quot.sound` (`Audit.lean`).
- [x] Each Lean docstring cites the right report item (checked against `system_report.aux`).

## Outcome
Everything checks. The proofs found one error in the report: Exercise 17's tighter curvature cap
`(1 − cos κS)/κ` holds only for κS ≤ π/2, not π. The report is corrected. The bound used in the code,
κS²/2, is valid for all S. What is not proved (modelling steps, the separating-axis test, Lemma 4.2,
the turning-vehicle region, the code itself) is listed in the README.

## Consolidation on 2 December 2026
Delivered research/code/report scope is consolidated into main. Empirical object coverage and contact validation are tracked in E04/E05. The status records completion of this ticket's deliverables.
