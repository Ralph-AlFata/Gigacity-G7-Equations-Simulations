import Mathlib

/-!
# The tracking tube

Report: Section 5.5, Theorem 5.2 (tracking tube).

The reachable set of the linear error dynamics is a zonotope `{c + G z : |z_j| ≤ 1}`. Theorem 5.2 rests on
three facts, proved here for any dimension and any number of generators:

* `zonotope_step`: one step `X⁺ = A X + E w` with `|w_j| ≤ 1` maps a zonotope to the zonotope with centre
  `A c` and generators `[A G | E]`. Applied once per step of the plan (with the step's own `A_k`), it gives
  the generator recursion `G_{k+1} = [A_k G_k | E_n diag(n̄) | E_w w̄_a]` of the theorem; the disturbance
  bounds are the scaling of `E`'s columns.
* `zonotope_extent`: on a zonotope, `|r·x − r·c| ≤ ‖rᵀ G‖₁` for any direction `r`; hence
  `zonotope_abs_le`: `|r·x| ≤ |r·c| + ‖rᵀ G‖₁`, the theorem's bound.
* `zonotope_extent_attained`: the bound is reached (the disturbance with the generators' signs).
-/

open Matrix Finset

namespace Horizon

/-- The zonotope with centre `c` and generators `G` (one column per independent bounded unknown). -/
def zonotope {n : ℕ} {ι : Type*} [Fintype ι] (c : Fin n → ℝ) (G : Matrix (Fin n) ι ℝ) :
    Set (Fin n → ℝ) :=
  {x | ∃ z : ι → ℝ, (∀ j, |z j| ≤ 1) ∧ x = c + G *ᵥ z}

/-- **One step of the tube.** If `x` is in the zonotope `(c, G)` and every new unknown `|w_j| ≤ 1`, then
`A x + E w` is in the zonotope `(A c, [A G | E])`. -/
theorem zonotope_step {n : ℕ} {ι κ : Type*} [Fintype ι] [Fintype κ] {c : Fin n → ℝ}
    {G : Matrix (Fin n) ι ℝ} (A : Matrix (Fin n) (Fin n) ℝ) (E : Matrix (Fin n) κ ℝ)
    {x : Fin n → ℝ} (hx : x ∈ zonotope c G) {w : κ → ℝ} (hw : ∀ j, |w j| ≤ 1) :
    A *ᵥ x + E *ᵥ w ∈ zonotope (A *ᵥ c) ((A * G).fromCols E) := by
  obtain ⟨z, hz, rfl⟩ := hx
  refine ⟨Sum.elim z w, ?_, ?_⟩
  · intro j
    cases j with
    | inl j => exact hz j
    | inr j => exact hw j
  · rw [fromCols_mulVec, mulVec_add, mulVec_mulVec]
    simp [add_assoc]

/-- **Extent of a zonotope** in a direction `r`: `|r·x − r·c| ≤ Σ_j |(rᵀ G)_j|`. -/
theorem zonotope_extent {n : ℕ} {ι : Type*} [Fintype ι] {c : Fin n → ℝ} {G : Matrix (Fin n) ι ℝ}
    (r : Fin n → ℝ) {x : Fin n → ℝ} (hx : x ∈ zonotope c G) :
    |r ⬝ᵥ x - r ⬝ᵥ c| ≤ ∑ j, |(r ᵥ* G) j| := by
  obtain ⟨z, hz, rfl⟩ := hx
  rw [dotProduct_add, add_sub_cancel_left, dotProduct_mulVec]
  unfold dotProduct
  calc |∑ j, (r ᵥ* G) j * z j| ≤ ∑ j, |(r ᵥ* G) j * z j| := abs_sum_le_sum_abs _ _
    _ ≤ ∑ j, |(r ᵥ* G) j| := Finset.sum_le_sum fun j _ => by
        rw [abs_mul]
        exact mul_le_of_le_one_right (abs_nonneg _) (hz j)

/-- **Theorem 5.2's bound**: `|r·x| ≤ |r·c| + ‖rᵀ G‖₁` (nominal part plus worst case). -/
theorem zonotope_abs_le {n : ℕ} {ι : Type*} [Fintype ι] {c : Fin n → ℝ} {G : Matrix (Fin n) ι ℝ}
    (r : Fin n → ℝ) {x : Fin n → ℝ} (hx : x ∈ zonotope c G) :
    |r ⬝ᵥ x| ≤ |r ⬝ᵥ c| + ∑ j, |(r ᵥ* G) j| := by
  have h := zonotope_extent r hx
  calc |r ⬝ᵥ x| = |r ⬝ᵥ c + (r ⬝ᵥ x - r ⬝ᵥ c)| := by ring_nf
    _ ≤ |r ⬝ᵥ c| + |r ⬝ᵥ x - r ⬝ᵥ c| := abs_add_le _ _
    _ ≤ |r ⬝ᵥ c| + ∑ j, |(r ᵥ* G) j| := by linarith

/-- **The bound is attained**: the point of the zonotope given by the signs of `rᵀ G`. -/
theorem zonotope_extent_attained {n : ℕ} {ι : Type*} [Fintype ι] (c : Fin n → ℝ)
    (G : Matrix (Fin n) ι ℝ) (r : Fin n → ℝ) :
    ∃ x ∈ zonotope c G, r ⬝ᵥ x - r ⬝ᵥ c = ∑ j, |(r ᵥ* G) j| := by
  set z : ι → ℝ := fun j => if 0 ≤ (r ᵥ* G) j then 1 else -1
  refine ⟨c + G *ᵥ z, ⟨z, fun j => by simp only [z]; split_ifs <;> simp, rfl⟩, ?_⟩
  rw [dotProduct_add, add_sub_cancel_left, dotProduct_mulVec]
  unfold dotProduct
  refine Finset.sum_congr rfl (fun j _ => ?_)
  simp only [z]
  split_ifs with h
  · rw [mul_one, abs_of_nonneg h]
  · rw [mul_neg_one, abs_of_neg (lt_of_not_ge h)]

end Horizon
