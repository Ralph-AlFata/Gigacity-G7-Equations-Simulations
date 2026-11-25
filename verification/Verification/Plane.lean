import Mathlib

/-!
# The plane, headings and the chord identity

Report: Section 4 (geometry toolbox), Exercise 3 (chord identity).

The plane is modelled as `ℂ`: its norm is the Euclidean length, a point `x + y i` is `(x, y)`, and
rotating a vector by `φ` is multiplying it by `h φ = e^{iφ}`.
-/

open Complex Real

namespace Horizon

/-- The unit vector with heading `θ`: `h θ = e^{iθ} = (cos θ, sin θ)`. -/
noncomputable def h (θ : ℝ) : ℂ := exp (θ * I)

@[simp] lemma norm_h (θ : ℝ) : ‖h θ‖ = 1 := by
  simp [h, norm_exp_ofReal_mul_I]

lemma h_re (θ : ℝ) : (h θ).re = Real.cos θ := exp_ofReal_mul_I_re θ

lemma h_im (θ : ℝ) : (h θ).im = Real.sin θ := exp_ofReal_mul_I_im θ

lemma h_eq (θ : ℝ) : h θ = (Real.cos θ : ℂ) + (Real.sin θ : ℂ) * I := by
  apply Complex.ext
  · rw [h_re]
    simp only [Complex.add_re, Complex.mul_re, Complex.ofReal_re, Complex.ofReal_im, Complex.I_re,
      Complex.I_im]
    ring
  · rw [h_im]
    simp only [Complex.add_im, Complex.mul_im, Complex.ofReal_re, Complex.ofReal_im, Complex.I_re,
      Complex.I_im]
    ring

/-- **Chord identity** (Exercise 3): `‖h a − h b‖ = 2 |sin((a − b)/2)|`. -/
theorem chord (a b : ℝ) : ‖h a - h b‖ = 2 * |Real.sin ((a - b) / 2)| := by
  have key : h a - h b = h b * (exp (I * ((a - b : ℝ) : ℂ)) - 1) := by
    have e : exp ((a : ℂ) * I) = exp ((b : ℂ) * I) * exp (I * ((a - b : ℝ) : ℂ)) := by
      rw [← Complex.exp_add]; congr 1; push_cast; ring
    simp only [h]; rw [e]; ring
  rw [key, norm_mul, norm_h, one_mul, norm_exp_I_mul_ofReal_sub_one]
  simp [Real.norm_eq_abs]

/-- Rotating a vector `r` by `φ` moves its tip by `2 |sin(φ/2)| ‖r‖` (second half of Exercise 3). -/
theorem rotate_moves (φ : ℝ) (r : ℂ) : ‖h φ * r - r‖ = 2 * |Real.sin (φ / 2)| * ‖r‖ := by
  have : h φ * r - r = (h φ - h 0) * r := by simp [h, sub_mul]
  rw [this, norm_mul, chord, sub_zero]

/-- A heading error of at most `e ≤ π` gives `|sin(x/2)| ≤ sin(e/2)`. Used in Lemma 1. -/
lemma abs_sin_half_le {x e : ℝ} (hx : |x| ≤ e) (he : e ≤ π) :
    |Real.sin (x / 2)| ≤ Real.sin (e / 2) := by
  have hpi := Real.pi_pos
  have ha : 0 ≤ |x| / 2 := by positivity
  have hsin_abs : |Real.sin (x / 2)| = Real.sin (|x| / 2) := by
    have hnn : 0 ≤ Real.sin (|x| / 2) :=
      Real.sin_nonneg_of_nonneg_of_le_pi ha (by linarith)
    rcases abs_cases x with ⟨hx', _⟩ | ⟨hx', _⟩
    · rw [hx']; exact abs_of_nonneg (by rwa [hx'] at hnn)
    · rw [hx', neg_div, Real.sin_neg] at hnn ⊢
      rw [abs_of_nonpos (by linarith)]
  rw [hsin_abs]
  exact Real.sin_le_sin_of_le_of_le_pi_div_two (by linarith) (by linarith) (by linarith)

lemma sin_half_nonneg {e : ℝ} (he0 : 0 ≤ e) (he : e ≤ π) : 0 ≤ Real.sin (e / 2) :=
  Real.sin_nonneg_of_nonneg_of_le_pi (by linarith) (by linarith [Real.pi_pos])

end Horizon
