import Mathlib

/-!
# The report's numerical checkpoints

Every checkpoint of the report that is a closed-form number, recomputed with exact rational arithmetic
or with certified bounds on `sin`, `cos` and `√`. (Checkpoints that need `e^{−π}` are left to the
symbolic theorems in `PurePursuit.lean`.)
-/

open Real

namespace Horizon.Checkpoints

/-! ### Geometry (Section 4) -/

/-- Exercise 5: the side gap between the ego and a car in the next lane. -/
example : (3.5 : ℝ) - (0.9995 + 0.885) = 1.6155 := by norm_num

/-- Exercise 7: `R_F = √(3.656² + 0.9995²) = 3.790` m (to 1 mm). -/
theorem RF_bounds : 3.789 < Real.sqrt (3.656 ^ 2 + 0.9995 ^ 2) ∧
    Real.sqrt (3.656 ^ 2 + 0.9995 ^ 2) < 3.791 := by
  constructor
  · rw [Real.lt_sqrt (by norm_num)]; norm_num
  · rw [Real.sqrt_lt' (by norm_num)]; norm_num

/-- Exercise 21: a median car's half-diagonal `r_k = √(3.89² + 1.77²)/2 ≈ 2.14`. -/
theorem rk_bounds : 2.13 < Real.sqrt (3.89 ^ 2 + 1.77 ^ 2) / 2 ∧
    Real.sqrt (3.89 ^ 2 + 1.77 ^ 2) / 2 < 2.14 := by
  constructor
  · rw [lt_div_iff₀ (by norm_num), Real.lt_sqrt (by norm_num)]; norm_num
  · rw [div_lt_iff₀ (by norm_num), Real.sqrt_lt' (by norm_num)]; norm_num

/-- Exercise 21: the baseline needs `3.79 + 2.14 + 0.2 + 0.3 = 6.43` m between centres at `τ = 0`. -/
example : (3.79 : ℝ) + 2.14 + 0.2 + 0.3 = 6.43 := by norm_num

/-! ### Certified values of `sin` and `cos` at the angles used -/

lemma sin_0025 : 0.0249973 < Real.sin 0.025 ∧ Real.sin 0.025 < 0.0249974 := by
  have h := Real.sin_bound (x := 0.025) (by norm_num [abs_of_pos])
  rw [abs_le] at h
  norm_num [abs_of_pos] at h
  constructor <;> linarith [h.1, h.2]

lemma sin_005 : 0.0499791 < Real.sin 0.05 ∧ Real.sin 0.05 < 0.0499792 := by
  have h := Real.sin_bound (x := 0.05) (by norm_num [abs_of_pos])
  rw [abs_le] at h
  norm_num [abs_of_pos] at h
  constructor <;> linarith [h.1, h.2]

lemma cos_005 : 0.99874 < Real.cos 0.05 ∧ Real.cos 0.05 < 0.99876 := by
  have h := Real.cos_bound (x := 0.05) (by norm_num [abs_of_pos])
  rw [abs_le] at h
  norm_num [abs_of_pos] at h
  constructor <;> linarith [h.1, h.2]

/-! ### The ego (Section 5) -/

/-- Exercise 9: `q̄ = 0.3 + 2·10·sin(0.025) = 0.80` m/s and `ρ(6.4) = 0.2 + 6.4 q̄ = 5.3` m. -/
theorem qbar_bounds :
    let q := 0.3 + 2 * 10 * Real.sin (0.05 / 2)
    0.7999 < q ∧ q < 0.8 ∧ 5.319 < 0.2 + q * 6.4 ∧ 0.2 + q * 6.4 < 5.32 := by
  intro q
  have h : (0.05 : ℝ) / 2 = 0.025 := by norm_num
  obtain ⟨h1, h2⟩ := sin_0025
  simp only [q, h]
  refine ⟨by linarith, by linarith, by linarith, by linarith⟩

/-- Exercise 10 (Lemma 5.1): `ρ = 0.2 + 2·3.790·sin(0.025) = 0.389` m. -/
theorem rho_bounds :
    0.3894 < 0.2 + 2 * 3.790 * Real.sin (0.05 / 2) ∧ 0.2 + 2 * 3.790 * Real.sin (0.05 / 2) < 0.3895 := by
  have h : (0.05 : ℝ) / 2 = 0.025 := by norm_num
  obtain ⟨h1, h2⟩ := sin_0025
  rw [h]; constructor <;> linarith

/-! ### Other road users (Section 6) -/

/-- Exercise 15: braking from 3.5 m/s at 10 m/s² covers 0.6125 m. -/
example : (4 - 0.5 : ℝ) ^ 2 / (2 * 10) = 0.6125 := by norm_num

/-- Exercise 16: the RSS lateral response moves at most 0.4 + 0.1 = 0.5 m. -/
example : (0.2 : ℝ) * 2 ^ 2 / 2 + (0.2 * 2) ^ 2 / (2 * 0.8) = 0.5 := by norm_num

/-- Exercise 6 / Lemma 4.2: `w'(0.05) = 0.885 cos 0.05 + 1.945 sin 0.05 = 0.981` m. -/
theorem wprime_bounds :
    0.981 < 0.885 * Real.cos 0.05 + 1.945 * Real.sin 0.05 ∧
      0.885 * Real.cos 0.05 + 1.945 * Real.sin 0.05 < 0.9812 := by
  obtain ⟨s1, s2⟩ := sin_005; obtain ⟨c1, c2⟩ := cos_005
  constructor <;> linarith

/-- The sideways reach `Λ(τ)` of the car of scene E1 (10 m/s, foreseeable set), valid for `τ ≤ 2` s
(during the RSS response): `sin ε_ψ · S⁺(τ) + (∫ν + μ) + w'(ε_ψ) + ε_p`. -/
noncomputable def lambdaE1 (τ : ℝ) : ℝ :=
  Real.sin 0.05 * (10.5 * τ + 1.75 * τ ^ 2) + (0.1 * τ ^ 2 + 0.1)
    + (0.885 * Real.cos 0.05 + 1.945 * Real.sin 0.05) + 0.3

/-- Exercise 18: `Λ(0) = 1.381` m and `Λ(1 s) = 2.093` m. -/
theorem lambdaE1_checkpoints :
    1.381 < lambdaE1 0 ∧ lambdaE1 0 < 1.3812 ∧ 2.093 < lambdaE1 1 ∧ lambdaE1 1 < 2.094 := by
  obtain ⟨s1, s2⟩ := sin_005; obtain ⟨c1, c2⟩ := cos_005
  simp only [lambdaE1]
  refine ⟨by nlinarith, by nlinarith, by nlinarith, by nlinarith⟩

/-- Exercise 23 (scene E1): the region of the car in the next lane stays clear of the ego's
(`3.5 − (0.9995 + 0.389) = 2.1115` m to the side) up to `τ = 1.02` s and has reached it by
`1.03` s, so `H_c ∈ [1.02, 1.03]` s: the report's 1.02 s. -/
theorem e1_contact_horizon :
    (∀ τ ∈ Set.Icc (0 : ℝ) 1.02, lambdaE1 τ < 3.5 - (0.9995 + 0.389)) ∧
      3.5 - (0.9995 + 0.389) < lambdaE1 1.03 := by
  obtain ⟨s1, s2⟩ := sin_005; obtain ⟨c1, c2⟩ := cos_005
  constructor
  · rintro τ ⟨h0, h1⟩
    simp only [lambdaE1]
    nlinarith [mul_nonneg h0 h0, mul_le_mul h1 h1 h0 (by norm_num : (0 : ℝ) ≤ 1.02)]
  · simp only [lambdaE1]
    nlinarith

/-! ### The horizon (Section 7) -/

/-- Exercise 22 (scene E2): `H_c = (4 − 0.689 + 0.6125)/4 = 0.981` s. -/
example : ((4 : ℝ) - (0.389 + 0.3) + (4 - 0.5) ^ 2 / (2 * 10)) / 4 = 0.980875 := by norm_num

/-- Exercise 24 (scene E2, `H_r`): `(4 − 0.689 + 0.6125 − 2)/4 = 0.481` s. -/
example : ((4 : ℝ) - (0.389 + 0.3) + (4 - 0.5) ^ 2 / (2 * 10) - 4 ^ 2 / (2 * 4)) / 4 = 0.480875 := by
  norm_num

end Horizon.Checkpoints
