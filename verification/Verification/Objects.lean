import Verification.Ego

/-!
# The other road users

Report: Section 6. Exercise 14 (the baseline's object bound), Exercise 15 (stopping distance),
Proposition 6.2 (the projection step of the lane-following region), Exercise 17 (curvature cap).
-/

open Complex Real Set

namespace Horizon

/-- `|sin x| ≤ sin e` when `|x| ≤ e ≤ π/2`. -/
lemma abs_sin_le_sin {x e : ℝ} (hx : |x| ≤ e) (he : e ≤ π / 2) : |Real.sin x| ≤ Real.sin e := by
  have h := abs_sin_half_le (x := 2 * x) (e := 2 * e)
    (by rw [abs_mul, abs_two]; linarith) (by linarith)
  simpa [mul_div_cancel_left₀ _ (two_ne_zero' ℝ)] using h

/-- `cos e ≤ cos x` when `|x| ≤ e ≤ π`. -/
lemma cos_le_cos_of_abs_le {x e : ℝ} (hx : |x| ≤ e) (he : e ≤ π) : Real.cos e ≤ Real.cos x := by
  rw [← Real.cos_abs x]
  exact Real.cos_le_cos_of_nonneg_of_le_pi (abs_nonneg x) he hx

/-- **The baseline's object bound** (Exercise 14). If the object's position and velocity at `t` are
known to within `εp`, `εv`, and its acceleration never exceeds `a` in any direction, then its centre
stays within `εp + εv τ + a τ²/2` of the constant-velocity prediction `ĉ + τ ŵ`. -/
theorem object_taylor {c w wd : ℝ → ℂ} {chat what : ℂ} {εp εv a T : ℝ}
    (hc : ∀ s, HasDerivAt c (w s) s) (hw : ∀ s, HasDerivAt w (wd s) s)
    (ha : ∀ s ∈ Ico 0 T, ‖wd s‖ ≤ a)
    (hp : ‖c 0 - chat‖ ≤ εp) (hv : ‖w 0 - what‖ ≤ εv) :
    ∀ τ ∈ Icc 0 T, ‖c τ - chat - (τ : ℂ) * what‖ ≤ εp + εv * τ + a * τ ^ 2 / 2 := by
  -- step 1: the velocity drifts by at most a s
  have hw1 : ∀ s ∈ Icc 0 T, ‖w s - w 0‖ ≤ a * s := by
    have := open_loop (err := fun s => w s - w 0) (ρ₀ := 0)
      (fun s => (hw s).sub_const (w 0)) (by simp) ha
    simpa using this
  -- step 2: the position's departure from constant velocity is at most a s² / 2
  set g : ℝ → ℂ := fun s => c s - c 0 - (s : ℂ) * w 0
  have hg : ∀ s, HasDerivAt g (w s - w 0) s := fun s => by
    have h1 : HasDerivAt (fun s : ℝ => (s : ℂ) * w 0) (w 0) s := by
      simpa using ((hasDerivAt_id s).ofReal_comp).mul_const (w 0)
    exact ((hc s).sub_const (c 0)).sub h1
  have hB : ∀ s, HasDerivAt (fun s => a * s ^ 2 / 2) (a * s) s := fun s => by
    have := ((hasDerivAt_pow 2 s).const_mul a).div_const 2
    convert this using 1; ring
  have hg_le : ∀ τ ∈ Icc 0 T, ‖g τ‖ ≤ a * τ ^ 2 / 2 :=
    image_norm_le_of_norm_deriv_right_le_deriv_boundary
      (fun s _ => (hg s).continuousAt.continuousWithinAt) (fun s _ => (hg s).hasDerivWithinAt)
      (by simp [g]) hB (fun s hs => hw1 s (Ico_subset_Icc_self hs))
  intro τ hτ
  have hτ0 : 0 ≤ τ := hτ.1
  have split : c τ - chat - (τ : ℂ) * what = g τ + (c 0 - chat) + (τ : ℂ) * (w 0 - what) := by
    simp only [g]; ring
  rw [split]
  calc ‖g τ + (c 0 - chat) + (τ : ℂ) * (w 0 - what)‖
      ≤ ‖g τ‖ + ‖c 0 - chat‖ + ‖(τ : ℂ) * (w 0 - what)‖ := norm_add₃_le
    _ = ‖g τ‖ + ‖c 0 - chat‖ + τ * ‖w 0 - what‖ := by
        rw [norm_mul, Complex.norm_real, Real.norm_eq_abs, abs_of_nonneg hτ0]
    _ ≤ a * τ ^ 2 / 2 + εp + τ * εv := by gcongr; exact hg_le τ hτ
    _ = εp + εv * τ + a * τ ^ 2 / 2 := by ring

/-- **Stopping distance** (Exercise 15): braking from speed `u` at `b > 0` covers `u² / (2b)`. -/
theorem stopping_distance {u b : ℝ} (hb : 0 < b) :
    ∫ s in (0 : ℝ)..(u / b), (u - b * s) = u ^ 2 / (2 * b) := by
  have hF : ∀ s ∈ uIcc 0 (u / b), HasDerivAt (fun s => u * s - b * s ^ 2 / 2) (u - b * s) s := by
    intro s _
    have h := ((hasDerivAt_id' s).const_mul u).sub (((hasDerivAt_pow 2 s).const_mul b).div_const 2)
    have e : u * 1 - b * ((2 : ℕ) * s ^ (2 - 1)) / 2 = u - b * s := by norm_num; ring
    rw [e] at h
    exact h
  rw [intervalIntegral.integral_eq_sub_of_hasDerivAt hF
    ((continuous_const.sub (continuous_const.mul continuous_id)).intervalIntegrable _ _)]
  field_simp
  ring

/-- **Projection step of Proposition 6.2 (lane-following region).** The centre moves a distance
`d ∈ [S⁻, S⁺]` along its true heading line, which is tilted by `δ`, `|δ| ≤ ε ≤ π/2`, against the
estimated heading, plus at most `D` sideways. In the estimated object frame the displacement
`z = (d + l i) h(δ)` then satisfies the bounds of the proposition:
`cos ε S⁻ − D sin ε ≤ Re z ≤ S⁺ + D sin ε` and `|Im z| ≤ sin ε S⁺ + D`. -/
theorem lane_projection {d l δ Sm Sp D ε : ℝ} (hSm : 0 ≤ Sm) (hd : Sm ≤ d) (hd' : d ≤ Sp)
    (hl : |l| ≤ D) (hδ : |δ| ≤ ε) (hε : ε ≤ π / 2) :
    let z : ℂ := ((d : ℂ) + (l : ℂ) * I) * h δ
    Real.cos ε * Sm - D * Real.sin ε ≤ z.re ∧ z.re ≤ Sp + D * Real.sin ε ∧
      |z.im| ≤ Real.sin ε * Sp + D := by
  intro z
  have hpi := Real.pi_pos
  have hε0 : 0 ≤ ε := le_trans (abs_nonneg _) hδ
  have hre : z.re = d * Real.cos δ - l * Real.sin δ := by
    simp only [z, h_eq, Complex.mul_re, Complex.add_re, Complex.add_im, Complex.mul_im,
      Complex.ofReal_re, Complex.ofReal_im, Complex.I_re, Complex.I_im]
    ring
  have him : z.im = d * Real.sin δ + l * Real.cos δ := by
    simp only [z, h_eq, Complex.mul_re, Complex.add_re, Complex.add_im, Complex.mul_im,
      Complex.ofReal_re, Complex.ofReal_im, Complex.I_re, Complex.I_im]
    ring
  have hcos : Real.cos ε ≤ Real.cos δ := cos_le_cos_of_abs_le hδ (by linarith)
  have hcos1 : Real.cos δ ≤ 1 := Real.cos_le_one δ
  have hcosε : 0 ≤ Real.cos ε := Real.cos_nonneg_of_mem_Icc ⟨by linarith, hε⟩
  have hsin : |Real.sin δ| ≤ Real.sin ε := abs_sin_le_sin hδ hε
  have hcosabs : |Real.cos δ| ≤ 1 := Real.abs_cos_le_one δ
  have hd0 : 0 ≤ d := le_trans hSm hd
  have hlsin : |l * Real.sin δ| ≤ D * Real.sin ε := by
    rw [abs_mul]; exact mul_le_mul hl hsin (abs_nonneg _) (le_trans (abs_nonneg _) hl)
  have hdsin : |d * Real.sin δ| ≤ Sp * Real.sin ε := by
    rw [abs_mul, abs_of_nonneg hd0]
    exact mul_le_mul hd' hsin (abs_nonneg _) (le_trans hd0 hd')
  have hlcos : |l * Real.cos δ| ≤ D := by
    rw [abs_mul]; nlinarith [abs_nonneg l, abs_nonneg (Real.cos δ)]
  refine ⟨?_, ?_, ?_⟩
  · rw [hre]
    have : Real.cos ε * Sm ≤ d * Real.cos δ := by nlinarith [mul_le_mul hd hcos hcosε hd0]
    have := le_abs_self (l * Real.sin δ)
    linarith
  · rw [hre]
    have : d * Real.cos δ ≤ d := by nlinarith
    have := le_abs_self (-(l * Real.sin δ))
    rw [abs_neg] at this
    linarith
  · rw [him]
    calc |d * Real.sin δ + l * Real.cos δ| ≤ |d * Real.sin δ| + |l * Real.cos δ| := abs_add_le _ _
      _ ≤ Real.sin ε * Sp + D := by linarith

/-- **Curvature cap** (Exercise 17). A path starting along a line whose heading `φ` turns by at most
`κ` per metre (`|φ(s)| ≤ κ s`) is, after arc length `σ`, at most `κ σ² / 2` from that line. -/
theorem curvature_cap {y φ : ℝ → ℝ} {κ S : ℝ}
    (hy : ∀ s, HasDerivAt y (Real.sin (φ s)) s) (hy0 : y 0 = 0)
    (hφ : ∀ s ∈ Ico 0 S, |φ s| ≤ κ * s) :
    ∀ σ ∈ Icc 0 S, |y σ| ≤ κ * σ ^ 2 / 2 := by
  have hB : ∀ s, HasDerivAt (fun s => κ * s ^ 2 / 2) (κ * s) s := fun s => by
    have := ((hasDerivAt_pow 2 s).const_mul κ).div_const 2
    convert this using 1; ring
  intro σ hσ
  have := image_norm_le_of_norm_deriv_right_le_deriv_boundary
    (fun s _ => (hy s).continuousAt.continuousWithinAt) (fun s _ => (hy s).hasDerivWithinAt)
    (by simp [hy0]) hB
    (fun s hs => by
      rw [Real.norm_eq_abs]
      exact le_trans Real.abs_sin_le_abs (hφ s hs)) hσ
  simpa [Real.norm_eq_abs] using this

/-- **The tighter curvature cap**, `(1 − cos κσ)/κ` (the circle of radius `1/κ`), holds while
`κ σ ≤ π/2`. (Beyond `π/2` it fails: a path that turns a quarter circle and then drives straight
sideways gets further from the line than the circle does.) -/
theorem curvature_cap_tight {y φ : ℝ → ℝ} {κ S : ℝ} (hκ : 0 < κ) (hS : κ * S ≤ π / 2)
    (hy : ∀ s, HasDerivAt y (Real.sin (φ s)) s) (hy0 : y 0 = 0)
    (hφ : ∀ s ∈ Ico 0 S, |φ s| ≤ κ * s) :
    ∀ σ ∈ Icc 0 S, |y σ| ≤ (1 - Real.cos (κ * σ)) / κ := by
  have hB : ∀ s, HasDerivAt (fun s => (1 - Real.cos (κ * s)) / κ) (Real.sin (κ * s)) s := by
    intro s
    have hκ0 : κ ≠ 0 := hκ.ne'
    have h1 := (Real.hasDerivAt_cos (κ * s)).comp s ((hasDerivAt_id s).const_mul κ)
    have := (h1.const_sub 1).div_const κ
    convert this using 1
    · rfl
    · rw [mul_one, neg_mul, neg_neg, mul_div_assoc, div_self hκ0, mul_one]
  intro σ hσ
  have := image_norm_le_of_norm_deriv_right_le_deriv_boundary
    (fun s _ => (hy s).continuousAt.continuousWithinAt) (fun s _ => (hy s).hasDerivWithinAt)
    (by simp [hy0]) hB
    (fun s hs => by
      rw [Real.norm_eq_abs]
      have hks : κ * s ≤ π / 2 := le_trans (by nlinarith [hs.2.le]) hS
      exact abs_sin_le_sin (hφ s hs) hks) hσ
  simpa [Real.norm_eq_abs] using this

end Horizon
