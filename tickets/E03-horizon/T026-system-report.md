# T026 — A report from first principles: the car, the other road users, the horizon, the system

**Type:** Task (documentation)
**Epic:** E03
**Status:** done
**Depends on:** T024, T025

## Goal
One self-contained, formal report that walks Ralph through everything from scratch (Ralph, 2026-11-25):
the system and the question, the data and frames, the ego car model, the other road users, the geometry,
the horizon, its validation, all results so far, and the open decisions. Ralph derives the key steps
himself, as numbered exercises with checkpoints and solutions.

## Inputs → Outputs
- Inputs: the T024 derivation, T025 results (`results/t025-trackers/run.log`), the tickets.
- Output: `docs/report/system_report.tex` and `docs/report/sections/*.tex`. Build with
  `cd docs/report && latexmk -pdf system_report.tex` (32 pages). The PDF is not committed, as for T024.

## Specification
- Assumes no prior knowledge. Each section uses only earlier ones.
- 25 exercises, each with a numerical checkpoint where possible, and full solutions in Appendix D.
- Every number is printed by a named script or taken from a named ticket or source. The numbers that
  came from one-off analyses of saved results are reprinted by `scripts/t026_report_numbers.py`
  (`uv run python scripts/t026_report_numbers.py`, about 15 s). No new experiments.
- States what is built, what is a prototype, and what is not built (question B has no answer yet).
- Takes the decision of 2026-11-24 into account: the deadline is H_c, and a fast safety layer owns the
  reaction. This supersedes T024's recommendation (D1: H_r). H_r is kept in its own section as the
  analysis that informs the safety layer.

## Acceptance criteria
- [x] Compiles with pdflatex/latexmk, no errors, no undefined references.
- [x] Every checkpoint recomputed by hand against the scripts' outputs (E1 H_c 1.02 s, car following
      0.981 / 0.481 s, ρ 0.389 m, 6.43 m, pure-pursuit 0.0086 / 0.161 m, Λ(1 s) 2.093 m).
- [x] Figures checked visually (timeline, disks vs boxes, object region).

## Outcome
Written and compiled. Open for Ralph's reading. Corrections go into this branch.

## Consolidation on 2 December 2026
Delivered research/code/report scope is consolidated into main. Empirical object coverage and contact validation are tracked in E04/E05. The status records completion of this ticket's deliverables.
