import Verification.Plane

/-!
# Pure pursuit

Report: Section 5.5. Eq. (9) (the pure-pursuit curvature `κ = 2 sin α / L`), Eqs. (11)–(12) (the
solution of the linearised error equation on a straight path, its overshoot and its peak).

The linearisation itself (small angles, `y_g ≈ y_L − e − L e_θ`) is a modelling step and is not
formalised; what is proved is everything that follows from the linear equation.
-/

open Complex Real

namespace Horizon

/-- **Eq. (9) (pure-pursuit curvature).** The circle of radius `R` tangent to the heading `θ` at the
rear axle `p` (centre `p + R i h(θ)`, on the left) passes through the goal point `p + L h(θ + α)`
exactly when `L = 2 R sin α`, i.e. its curvature is `1/R = 2 sin α / L`. -/
theorem pp_circle (p : ℂ) (θ α L R : ℝ) (hL : 0 < L) (hR : 0 < R) :
    ‖(p + (L : ℂ) * h (θ + α)) - (p + (R : ℂ) * I * h θ)‖ = R ↔ L = 2 * R * Real.sin α := by
  have hsplit : (p + (L : ℂ) * h (θ + α)) - (p + (R : ℂ) * I * h θ)
      = h θ * ((L : ℂ) * h α - (R : ℂ) * I) := by
    have : h (θ + α) = h θ * h α := by
      simp only [h]; push_cast; rw [← Complex.exp_add]; congr 1; ring
    rw [this]; ring
  have hsq : ‖(L : ℂ) * h α - (R : ℂ) * I‖ ^ 2 = L ^ 2 - 2 * L * R * Real.sin α + R ^ 2 := by
    rw [Complex.sq_norm, Complex.normSq_apply, h_eq]
    simp only [Complex.sub_re, Complex.sub_im, Complex.mul_re, Complex.mul_im, Complex.add_re,
      Complex.add_im, Complex.ofReal_re, Complex.ofReal_im, Complex.I_re, Complex.I_im]
    nlinarith [Real.sin_sq_add_cos_sq α]
  rw [hsplit, norm_mul, norm_h, one_mul]
  constructor
  · intro hn
    have : L ^ 2 - 2 * L * R * Real.sin α + R ^ 2 = R ^ 2 := by rw [← hsq, hn]
    have : L * (L - 2 * R * Real.sin α) = 0 := by linarith
    rcases mul_eq_zero.mp this with h0 | h0
    · linarith
    · linarith
  · intro hLR
    have : ‖(L : ℂ) * h α - (R : ℂ) * I‖ ^ 2 = R ^ 2 := by rw [hsq, hLR]; ring
    exact (sq_eq_sq₀ (norm_nonneg _) hR.le).mp this

/-- The derivative of a damped oscillation `e^{−a s} (A cos(a s) + B sin(a s))` has the same form, with
`A' = a (B − A)` and `B' = −a (A + B)`. -/
lemma hasDerivAt_damped (a A B s : ℝ) :
    HasDerivAt (fun s => Real.exp (-a * s) * (A * Real.cos (a * s) + B * Real.sin (a * s)))
      (Real.exp (-a * s) * (a * (B - A) * Real.cos (a * s) + -a * (A + B) * Real.sin (a * s))) s := by
  have he := (Real.hasDerivAt_exp (-a * s)).comp s ((hasDerivAt_id s).const_mul (-a))
  have hc := (Real.hasDerivAt_cos (a * s)).comp s ((hasDerivAt_id s).const_mul a)
  have hs := (Real.hasDerivAt_sin (a * s)).comp s ((hasDerivAt_id s).const_mul a)
  have := he.mul ((hc.const_mul A).add (hs.const_mul B))
  convert this using 1
  · rfl
  · simp only [Pi.add_apply, Function.comp]
    ring

/-- The pure-pursuit lateral error, `x = s/L`: `e(s) = e^{−x} (e₀ cos x + (e₀ + L θ₀) sin x)`. -/
noncomputable def ppErr (L e₀ θ₀ s : ℝ) : ℝ :=
  Real.exp (-(1 / L) * s) * (e₀ * Real.cos (1 / L * s) + (e₀ + L * θ₀) * Real.sin (1 / L * s))

/-- Its derivative `e'(s)`. -/
noncomputable def ppErr' (L e₀ θ₀ s : ℝ) : ℝ :=
  Real.exp (-(1 / L) * s) * ((1 / L) * ((e₀ + L * θ₀) - e₀) * Real.cos (1 / L * s)
    + -(1 / L) * (e₀ + (e₀ + L * θ₀)) * Real.sin (1 / L * s))

/-- **Eqs. (11)–(12) (solving it).** `e` solves `e'' + (2/L) e' + (2/L²) e = 0` with `e(0) = e₀` and
`e'(0) = θ₀`. -/
theorem pp_solution (L e₀ θ₀ : ℝ) (hL : 0 < L) :
    (∀ s, HasDerivAt (ppErr L e₀ θ₀) (ppErr' L e₀ θ₀ s) s) ∧
    (∀ s, ∃ e'' : ℝ, HasDerivAt (ppErr' L e₀ θ₀) e'' s ∧
        e'' + (2 / L) * ppErr' L e₀ θ₀ s + (2 / L ^ 2) * ppErr L e₀ θ₀ s = 0) ∧
    ppErr L e₀ θ₀ 0 = e₀ ∧ ppErr' L e₀ θ₀ 0 = θ₀ := by
  have hL0 : L ≠ 0 := hL.ne'
  refine ⟨fun s => hasDerivAt_damped (1 / L) e₀ (e₀ + L * θ₀) s, fun s => ?_, ?_, ?_⟩
  · refine ⟨_, hasDerivAt_damped (1 / L) ((1 / L) * ((e₀ + L * θ₀) - e₀))
      (-(1 / L) * (e₀ + (e₀ + L * θ₀))) s, ?_⟩
    simp only [ppErr, ppErr']
    field_simp
    ring
  · simp [ppErr]
  · simp only [ppErr', mul_zero, neg_mul, Real.exp_zero, Real.cos_zero, Real.sin_zero]
    field_simp
    ring

/-- **Overshoot** (after Eq. (12)): from an offset alone, at `x = π` the error is `−e₀ e^{−π}`
(about 4.3 % of `e₀`, on the other side). -/
theorem pp_overshoot (L e₀ : ℝ) (hL : 0 < L) : ppErr L e₀ 0 (Real.pi * L) = -e₀ * Real.exp (-Real.pi) := by
  have hL0 : L ≠ 0 := hL.ne'
  have hx : 1 / L * (Real.pi * L) = Real.pi := by field_simp
  have hx' : -(1 / L) * (Real.pi * L) = -Real.pi := by field_simp
  simp only [ppErr, hx, hx', Real.cos_pi, Real.sin_pi]
  ring

/-- **Peak** (after Eq. (12)): from a heading error alone, the error is stationary at `x = π/4`, where it
equals `L θ₀ e^{−π/4} sin(π/4) = L θ₀ e^{−π/4} √2 / 2 ≈ 0.322 L θ₀`. -/
theorem pp_peak (L θ₀ : ℝ) (hL : 0 < L) :
    ppErr' L 0 θ₀ (L * (Real.pi / 4)) = 0 ∧
    ppErr L 0 θ₀ (L * (Real.pi / 4)) = L * θ₀ * Real.exp (-(Real.pi / 4)) * (Real.sqrt 2 / 2) := by
  have hL0 : L ≠ 0 := hL.ne'
  have hx : 1 / L * (L * (Real.pi / 4)) = Real.pi / 4 := by field_simp
  have hx' : -(1 / L) * (L * (Real.pi / 4)) = -(Real.pi / 4) := by field_simp
  constructor
  · simp only [ppErr', hx, hx', Real.cos_pi_div_four, Real.sin_pi_div_four]
    ring
  · simp only [ppErr, hx, hx', Real.cos_pi_div_four, Real.sin_pi_div_four]
    ring

end Horizon
