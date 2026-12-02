import Verification.Objects

/-!
# The contact horizon `H_c`

Report: Section 7. Definition 7.2 (`H_c`), Theorem 7.3 (its guarantee), Proposition 7.4 (car following
in closed form).
-/

open Set

namespace Horizon

section Guarantee

variable {X ι : Type*}

/-- The instants in `[0, T]` at which the ego region `E` meets some object's predicted region `O k`. -/
def contactTimes (E : ℝ → Set X) (O : ι → ℝ → Set X) (T : ℝ) : Set ℝ :=
  {s | s ∈ Icc 0 T ∧ ∃ k, (E s ∩ O k s).Nonempty}

open Classical in
/-- **Definition 7.2.** `H_c` is the first contact time, or `T` (capped) if there is none. -/
noncomputable def Hc (E : ℝ → Set X) (O : ι → ℝ → Set X) (T : ℝ) : ℝ :=
  if (contactTimes E O T).Nonempty then sInf (contactTimes E O T) else T

/-- **Theorem 7.3 (the guarantee of `H_c`).** If the ego's true body stays in its region `E` and every
object's true body stays in its predicted region `O k`, then before `H_c` no body touches the ego. -/
theorem hc_guarantee (E : ℝ → Set X) (O : ι → ℝ → Set X) (T : ℝ)
    (ego : ℝ → Set X) (body : ι → ℝ → Set X)
    (hE : ∀ τ, ego τ ⊆ E τ) (hO : ∀ k τ, body k τ ⊆ O k τ)
    {τ : ℝ} (h0 : 0 ≤ τ) (hτ : τ < Hc E O T) (k : ι) :
    ego τ ∩ body k τ = ∅ := by
  by_contra hne
  obtain ⟨x, hxe, hxb⟩ := Set.ne_empty_iff_nonempty.mp hne
  have hmeet : (E τ ∩ O k τ).Nonempty := ⟨x, hE τ hxe, hO k τ hxb⟩
  have hbdd : BddBelow (contactTimes E O T) := ⟨0, fun _ ha => ha.1.1⟩
  unfold Hc at hτ
  split_ifs at hτ with hS
  · -- some contact exists: τ < sInf, but τ would be a contact time below or at T
    obtain ⟨s, hs⟩ := hS
    have hτT : τ ≤ T := by
      have : sInf (contactTimes E O T) ≤ s := csInf_le hbdd hs
      linarith [hs.1.2]
    have hmem : τ ∈ contactTimes E O T := ⟨⟨h0, hτT⟩, k, hmeet⟩
    have := csInf_le hbdd hmem
    linarith
  · -- no contact at all in [0, T], yet τ ∈ [0, T) meets
    exact hS ⟨τ, ⟨h0, hτ.le⟩, k, hmeet⟩

end Guarantee

section Following

/-- The lead's least distance travelled after `τ`, braking from `vf` at `b` and then standing
(no reversing): `S⁻(τ)`. -/
noncomputable def Sminus (vf b τ : ℝ) : ℝ :=
  if τ ≤ vf / b then vf * τ - b * τ ^ 2 / 2 else vf ^ 2 / (2 * b)

/-- Before the lead stops, `S⁻(τ) = ∫₀^τ (vf − b s) ds`. -/
theorem Sminus_eq_integral {vf b τ : ℝ} (hτ : τ ≤ vf / b) :
    Sminus vf b τ = ∫ s in (0 : ℝ)..τ, (vf - b * s) := by
  have hF : ∀ s ∈ uIcc 0 τ, HasDerivAt (fun s => vf * s - b * s ^ 2 / 2) (vf - b * s) s := by
    intro s _
    have h := ((hasDerivAt_id' s).const_mul vf).sub (((hasDerivAt_pow 2 s).const_mul b).div_const 2)
    have e : vf * 1 - b * ((2 : ℕ) * s ^ (2 - 1)) / 2 = vf - b * s := by norm_num; ring
    rw [e] at h
    exact h
  rw [intervalIntegral.integral_eq_sub_of_hasDerivAt hF
    ((continuous_const.sub (continuous_const.mul continuous_id)).intervalIntegrable _ _)]
  simp [Sminus, hτ]

variable {g m vf ve b τs : ℝ}

/-- After it has stopped, `S⁻(τs) = vf²/(2b)`; also at the stopping instant itself. -/
lemma Sminus_after_stop (hb : 0 < b) (hstop : vf / b ≤ τs) : Sminus vf b τs = vf ^ 2 / (2 * b) := by
  unfold Sminus
  split_ifs with h
  · have : τs = vf / b := le_antisymm h hstop
    subst this
    field_simp
    ring
  · rfl

/-- **Proposition 7.4, part 1: clear before `τs`.** The ego (front at `ve τ`, margin `m`) follows a lead
whose rear starts `g` ahead and travels at least `S⁻`. With `vf ≤ ve` and the lead stopped by `τs`,
where `ve τs = g − m + vf²/(2b)`, the regions are strictly apart at every `τ ∈ [0, τs)`. -/
theorem following_clear (hb : 0 < b) (hvf : 0 ≤ vf) (hve : vf ≤ ve) (hve0 : 0 < ve)
    (hτs : ve * τs = g - m + vf ^ 2 / (2 * b)) (hstop : vf / b ≤ τs)
    {τ : ℝ} (h0 : 0 ≤ τ) (hτ : τ < τs) :
    ve * τ < g - m + Sminus vf b τ := by
  have hvfb : vf ≤ b * τs := by rwa [div_le_iff₀ hb, mul_comm] at hstop
  unfold Sminus
  split_ifs with h
  · -- before the lead stops: compare ve (τs − τ) with (vf − bτ)²/(2b)
    have hbτ : b * τ ≤ vf := by rwa [le_div_iff₀ hb, mul_comm] at h
    set d := vf - b * τ with hd
    have hd0 : 0 ≤ d := by linarith
    have hdτ : d ≤ b * (τs - τ) := by linarith
    have hdvf : d ≤ ve := by nlinarith
    have key : d ^ 2 < 2 * b * (ve * (τs - τ)) := by
      rcases eq_or_lt_of_le hd0 with hd00 | hdpos
      · have h1 : 0 < ve * (τs - τ) := mul_pos hve0 (by linarith)
        rw [← hd00]; nlinarith
      · nlinarith [mul_le_mul hdvf hdτ hd0 hve0.le]
    have expand : d ^ 2 / (2 * b) = vf ^ 2 / (2 * b) - vf * τ + b * τ ^ 2 / 2 := by
      rw [hd]; field_simp; ring
    have : d ^ 2 / (2 * b) < ve * (τs - τ) := by
      rw [div_lt_iff₀ (by positivity)]; linarith
    linarith
  · -- after the lead stops: the gap closes linearly and reaches zero only at τs
    have : ve * τ < ve * τs := mul_lt_mul_of_pos_left hτ hve0
    linarith

/-- **Proposition 7.4, part 2: contact at `τs`.** So `H_c = τs = (g − m + vf²/(2b)) / ve`. -/
theorem following_contact (hb : 0 < b) (hstop : vf / b ≤ τs)
    (hτs : ve * τs = g - m + vf ^ 2 / (2 * b)) :
    ve * τs = g - m + Sminus vf b τs := by
  rw [Sminus_after_stop hb hstop, hτs]

end Following

end Horizon
