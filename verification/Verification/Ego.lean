import Verification.Plane

/-!
# The ego car

Report: Section 5. Lemma 5.1 (ego body under tracking error, isotropic form), Eq. (6) and Section 5.3
(velocity mismatch and the baseline's open-loop allowance `ρ₀ + q̄ τ`).
-/

open Complex Real Set

namespace Horizon

/-- **Lemma 5.1 (ego body under tracking error).** A body point with rig coordinates `r`, `‖r‖ ≤ R`,
is at `p + h θ * r`; on the plan it would be at `pr + h ψ * r`. If the rear axle is within `ρp` of the
plan and the heading within `e ≤ π`, the point is within `ρp + 2 R sin(e/2)` of its planned position. -/
theorem ego_body {p pr r : ℂ} {θ ψ ρp e R : ℝ}
    (hp : ‖p - pr‖ ≤ ρp) (hθ : |θ - ψ| ≤ e) (he : e ≤ π) (hr : ‖r‖ ≤ R) :
    ‖(p + h θ * r) - (pr + h ψ * r)‖ ≤ ρp + 2 * Real.sin (e / 2) * R := by
  have he0 : 0 ≤ e := le_trans (abs_nonneg _) hθ
  have hs := abs_sin_half_le hθ he
  have hs0 := sin_half_nonneg he0 he
  calc ‖(p + h θ * r) - (pr + h ψ * r)‖ = ‖(p - pr) + (h θ - h ψ) * r‖ := by ring_nf
    _ ≤ ‖p - pr‖ + ‖h θ - h ψ‖ * ‖r‖ := by rw [← norm_mul]; exact norm_add_le _ _
    _ = ‖p - pr‖ + 2 * |Real.sin ((θ - ψ) / 2)| * ‖r‖ := by rw [chord]
    _ ≤ ρp + 2 * Real.sin (e / 2) * R := by
        gcongr

/-- **Velocity mismatch** (Eq. (6)): for speeds `v`, `vr ≥ 0` along headings `θ`, `ψ`,
`‖v h(θ) − vr h(ψ)‖ ≤ |v − vr| + 2 vr |sin((θ − ψ)/2)|`. -/
theorem velocity_mismatch (v vr θ ψ : ℝ) (hvr : 0 ≤ vr) :
    ‖(v : ℂ) * h θ - (vr : ℂ) * h ψ‖ ≤ |v - vr| + 2 * vr * |Real.sin ((θ - ψ) / 2)| := by
  calc ‖(v : ℂ) * h θ - (vr : ℂ) * h ψ‖ = ‖((v - vr : ℝ) : ℂ) * h θ + (vr : ℂ) * (h θ - h ψ)‖ := by
        push_cast; ring_nf
    _ ≤ ‖((v - vr : ℝ) : ℂ) * h θ‖ + ‖(vr : ℂ) * (h θ - h ψ)‖ := norm_add_le _ _
    _ = |v - vr| + 2 * vr * |Real.sin ((θ - ψ) / 2)| := by
        rw [norm_mul, norm_mul, norm_h, chord, Complex.norm_real, Complex.norm_real,
          Real.norm_eq_abs, Real.norm_eq_abs, abs_of_nonneg hvr]
        ring

/-- **Open-loop growth** (Section 5.3): if the position error starts within `ρ₀` and its
rate of change never exceeds `q`, then after `τ` it is within `ρ₀ + q τ`. -/
theorem open_loop {err err' : ℝ → ℂ} {ρ₀ q T : ℝ}
    (hd : ∀ s, HasDerivAt err (err' s) s) (h0 : ‖err 0‖ ≤ ρ₀)
    (hq : ∀ s ∈ Ico 0 T, ‖err' s‖ ≤ q) :
    ∀ τ ∈ Icc 0 T, ‖err τ‖ ≤ ρ₀ + q * τ := by
  have hB : ∀ s, HasDerivAt (fun s => ρ₀ + q * s) q s := fun s => by
    simpa using ((hasDerivAt_id s).const_mul q).const_add ρ₀
  intro τ hτ
  exact image_norm_le_of_norm_deriv_right_le_deriv_boundary
    (fun s _ => (hd s).continuousAt.continuousWithinAt)
    (fun s _ => (hd s).hasDerivWithinAt) (by simpa using h0) hB hq hτ

/-- **The baseline's ego allowance** (Section 5.3): a car and its plan both move along their headings,
`ṗ = v h(θ)`, `ṗref = vref h(ψ)`. If `|v − vref| ≤ ēv`, `0 ≤ vref ≤ v̄`, `|θ − ψ| ≤ ēθ ≤ π` and the
error starts within `ρ₀`, then `‖p τ − pref τ‖ ≤ ρ₀ + q̄ τ` with `q̄ = ēv + 2 v̄ sin(ēθ/2)`. -/
theorem baseline_allowance {p pr : ℝ → ℂ} {v vr θ ψ : ℝ → ℝ} {ρ₀ ev vbar eθ T : ℝ}
    (hp : ∀ s, HasDerivAt p ((v s : ℂ) * h (θ s)) s)
    (hpr : ∀ s, HasDerivAt pr ((vr s : ℂ) * h (ψ s)) s)
    (h0 : ‖p 0 - pr 0‖ ≤ ρ₀)
    (hv : ∀ s ∈ Ico 0 T, |v s - vr s| ≤ ev)
    (hvr : ∀ s ∈ Ico 0 T, 0 ≤ vr s ∧ vr s ≤ vbar)
    (hθ : ∀ s ∈ Ico 0 T, |θ s - ψ s| ≤ eθ) (heθ : eθ ≤ π) :
    ∀ τ ∈ Icc 0 T, ‖p τ - pr τ‖ ≤ ρ₀ + (ev + 2 * vbar * Real.sin (eθ / 2)) * τ := by
  refine open_loop (err := fun s => p s - pr s) (fun s => (hp s).sub (hpr s)) h0 ?_
  intro s hs
  obtain ⟨hvr0, hvr1⟩ := hvr s hs
  have heθ0 : 0 ≤ eθ := le_trans (abs_nonneg _) (hθ s hs)
  calc ‖(v s : ℂ) * h (θ s) - (vr s : ℂ) * h (ψ s)‖
      ≤ |v s - vr s| + 2 * vr s * |Real.sin ((θ s - ψ s) / 2)| := velocity_mismatch _ _ _ _ hvr0
    _ ≤ ev + 2 * vbar * Real.sin (eθ / 2) := by
        have hs1 := abs_sin_half_le (hθ s hs) heθ
        have hs0 : 0 ≤ |Real.sin ((θ s - ψ s) / 2)| := abs_nonneg _
        have hsn := sin_half_nonneg heθ0 heθ
        have := hv s hs
        nlinarith [mul_le_mul hvr1 hs1 hs0 (le_trans hvr0 hvr1)]

end Horizon
