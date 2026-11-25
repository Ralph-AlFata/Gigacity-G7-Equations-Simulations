import Verification.Plane

/-!
# Inflated sets

Report: Section 4, Lemma 4.1 and Exercise 4 (margins add); Proposition 6.3 and Exercise 20 (the
pedestrian's two disks).
-/

open Complex Set

namespace Horizon

/-- `A ⊕ D_a`: every point within distance `a` of `A`. -/
def inflate (A : Set ℂ) (a : ℝ) : Set ℂ := {z | ∃ x ∈ A, ‖z - x‖ ≤ a}

/-- **Lemma 4.1 (inflated sets).** `A ⊕ D_a` and `B ⊕ D_b` share a point exactly when some
`x ∈ A`, `y ∈ B` are within `a + b` of each other: margins add.
(The report states it with `dist(A, B)`, the minimum over pairs, which exists for compact sets; this
pointwise form is the content of the lemma and needs no compactness.) -/
theorem inflate_meet_iff {A B : Set ℂ} {a b : ℝ} (ha : 0 ≤ a) (hb : 0 ≤ b) :
    (inflate A a ∩ inflate B b).Nonempty ↔ ∃ x ∈ A, ∃ y ∈ B, ‖x - y‖ ≤ a + b := by
  constructor
  · rintro ⟨z, ⟨x, hx, hzx⟩, ⟨y, hy, hzy⟩⟩
    refine ⟨x, hx, y, hy, ?_⟩
    calc ‖x - y‖ = ‖(z - y) - (z - x)‖ := by ring_nf
      _ ≤ ‖z - y‖ + ‖z - x‖ := norm_sub_le _ _
      _ ≤ a + b := by linarith
  · rintro ⟨x, hx, y, hy, hxy⟩
    rcases eq_or_lt_of_le (add_nonneg ha hb) with hab | hab
    · -- a + b = 0: then a = b = 0 and x = y
      have ha0 : a = 0 := by linarith
      have hb0 : b = 0 := by linarith
      have : x = y := by
        have : ‖x - y‖ = 0 := le_antisymm (by linarith) (norm_nonneg _)
        exact sub_eq_zero.mp (norm_eq_zero.mp this)
      exact ⟨x, ⟨x, hx, by simp [ha0]⟩, ⟨y, hy, by simp [this, hb0]⟩⟩
    · -- the point a/(a+b) of the way from x to y
      set t : ℝ := a / (a + b)
      have ht0 : 0 ≤ t := div_nonneg ha (le_of_lt hab)
      have ht1 : 1 - t = b / (a + b) := by simp only [t]; field_simp; ring
      refine ⟨x + (t : ℂ) * (y - x), ⟨x, hx, ?_⟩, ⟨y, hy, ?_⟩⟩
      · have : x + (t : ℂ) * (y - x) - x = (t : ℂ) * (y - x) := by ring
        rw [this, norm_mul, Complex.norm_real, Real.norm_eq_abs, abs_of_nonneg ht0, norm_sub_rev]
        calc t * ‖x - y‖ ≤ t * (a + b) := by gcongr
          _ = a := by simp only [t]; field_simp
      · have : x + (t : ℂ) * (y - x) - y = ((1 - t : ℝ) : ℂ) * (x - y) := by push_cast; ring
        rw [this, norm_mul, Complex.norm_real, Real.norm_eq_abs, ht1,
          abs_of_nonneg (div_nonneg hb (le_of_lt hab))]
        calc b / (a + b) * ‖x - y‖ ≤ b / (a + b) * (a + b) := by
              gcongr
          _ = b := by field_simp

/-- Disjointness form: the inflated sets are disjoint iff every pair is more than `a + b` apart. -/
theorem inflate_disjoint_iff {A B : Set ℂ} {a b : ℝ} (ha : 0 ≤ a) (hb : 0 ≤ b) :
    inflate A a ∩ inflate B b = ∅ ↔ ∀ x ∈ A, ∀ y ∈ B, a + b < ‖x - y‖ := by
  rw [← not_nonempty_iff_eq_empty, inflate_meet_iff ha hb]
  simp only [not_exists, not_and, not_le]

/-- **The pedestrian's two disks** (Exercise 20): if the ego region misses either disk, it misses their
intersection, so the margin to a pedestrian is the larger of the two margins. -/
theorem miss_inter_of_miss_either {E D₁ D₂ : Set ℂ} (h : E ∩ D₁ = ∅ ∨ E ∩ D₂ = ∅) :
    E ∩ (D₁ ∩ D₂) = ∅ := by
  rcases h with h | h
  · exact Set.eq_empty_of_subset_empty (h ▸ inter_subset_inter_right E inter_subset_left)
  · exact Set.eq_empty_of_subset_empty (h ▸ inter_subset_inter_right E inter_subset_right)

end Horizon
