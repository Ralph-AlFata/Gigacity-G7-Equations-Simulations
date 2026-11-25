import Mathlib

/-!
# The rule of three

Report: Section 9, Exercise 25. With no violation in `n` independent trials, any violation probability
`p` with `p n ≥ 3` would have produced that outcome with probability below 5 %; so `3/n` is (slightly
above) the 95 % upper confidence bound.
-/

open Real

namespace Horizon

/-- `(1 − p)^n ≤ e^{−p n}`. -/
lemma one_sub_pow_le_exp {p : ℝ} (n : ℕ) (hp1 : p ≤ 1) : (1 - p) ^ n ≤ Real.exp (-(p * n)) := by
  have h0 : 0 ≤ 1 - p := by linarith
  have h1 : 1 - p ≤ Real.exp (-p) := by linarith [Real.add_one_le_exp (-p)]
  calc (1 - p) ^ n ≤ Real.exp (-p) ^ n := pow_le_pow_left₀ h0 h1 n
    _ = Real.exp (-(p * n)) := by rw [← Real.exp_natCast_mul]; ring_nf

/-- `e³ > 20`, so `e^{−3} < 0.05`. -/
lemma exp_neg_three_lt : Real.exp (-3) < 0.05 := by
  have he : (2.7182818283 : ℝ) < Real.exp 1 := Real.exp_one_gt_d9
  have h3 : Real.exp 3 = Real.exp 1 ^ 3 := by rw [← Real.exp_natCast_mul]; norm_num
  have h20 : (20 : ℝ) < Real.exp 3 := by
    rw [h3]; nlinarith [pow_lt_pow_left₀ he (by norm_num) (by norm_num : (3 : ℕ) ≠ 0)]
  rw [Real.exp_neg]
  rw [inv_lt_comm₀ (Real.exp_pos 3) (by norm_num)]
  norm_num
  linarith

/-- **Exercise 25 (rule of three).** If `p n ≥ 3`, the chance of `n` independent trials with no
violation is below 5 %. -/
theorem rule_of_three {p : ℝ} {n : ℕ} (hp1 : p ≤ 1) (h3 : 3 ≤ p * n) : (1 - p) ^ n < 0.05 := by
  calc (1 - p) ^ n ≤ Real.exp (-(p * n)) := one_sub_pow_le_exp n hp1
    _ ≤ Real.exp (-3) := Real.exp_le_exp.mpr (by linarith)
    _ < 0.05 := exp_neg_three_lt

end Horizon
