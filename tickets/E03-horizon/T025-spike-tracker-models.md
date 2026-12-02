# T025 — Tracker (pure-pursuit) models for the ego tube and for other drivers

**Type:** Spike
**Epic:** E03
**Status:** done
**Depends on:** T024
**Timebox:** one day

## Question
Ralph's suggestion (2026-11-24): assume rational drivers who follow their path with a tracker such as
pure pursuit. Their errors are then corrected and do not accumulate, and we stay only minimally
optimistic about their next action. Does this help H, for (a) the ego's own tracking allowance and
(b) the other vehicles' predicted regions?

## Why it matters
The baseline's ego allowance ρ0 + q̄τ grows linearly forever (T024, Problem 3). The revised derivation
replaces it with a constant tube whose value is only an assumption (D6). For other vehicles, the sideways
term of Proposition 3 is the RSS lateral response. A tracker model would give both a structural reason
(closed-loop correction) and numbers from controller and driver-model literature.

## Method
- [x] Bracket first: how much can any ego tube buy? (ρ swept to 0; baseline with a constant tube.)
- [x] Diagnosis: which objects make H_r = 0?
- [x] (a) Ego: kinematic bicycle (wheelbase from `meta.json`), pure pursuit with lookahead L = max(L_min, k·v),
      steering delay, steering limit from κ_max. Worst case over the 5 initial errors (0, 0), (±ρ0, ±ē_θ).
      Per-plan tube from the plan alone (causal; works for Alpamayo plans), then H_c / H_r with it.
- [x] (b) Others: pure-pursuit lane tracking (linearised, closed form) instead of the RSS lateral response,
      with and without a lane map; scene E1.
- [x] Sources for k, L_min, the steering delay and the human preview time (below).

## Sources for the numbers (checked against the primary where marked)
| Quantity | Values used | Source |
|---|---|---|
| Ego lookahead L = clamp(k·v, L_min, L_max) | k swept 0.1–1.0 s, 3–25 m | Snider 2009, CMU-RI-TR-09-08, §2.2.1 and Figs. 11, 13 |
| | 2.24·v, 3–12 m | Kuwata et al. 2009 (MIT Talos), IEEE TCST 17(5), §VI-A, doi:10.1109/TCST.2008.2012116 |
| | 2.4·v, 4.35–15 m | Autoware Universe `autoware_pure_pursuit` defaults (software, not peer-reviewed), commit c056bcb |
| | (no gain given) | Coulter 1992, CMU-RI-TR-92-01 |
| Steering actuator | pure delay 0.2 s + first-order lag 0.2 s (measured, Lincoln MKZ drive-by-wire) | Xu, Peng & Tang 2021, IEEE T-ITS 22(5), §II-B, §III-A, doi:10.1109/TITS.2020.2978417 |
| | lag 0.3 s, slew 0.3294 rad/s road wheel | Kuwata et al. 2009, §VII-A |
| | delay 0.24 s, lag 0.27 s | Autoware MPC lateral controller defaults (software) |
| Human preview time T_p | ≈ 1 s | Donges 1977, 13th Conf. Manual Control, pp. 165–171 (anticipation time T_A, read from Fig. 8) |
| | 1–2 s | Land & Lee 1994, Nature 369 (tangent point); Lappi 2022, Front. Psychol. 13:821440 (guiding fixations ≈ 2 s) |
| Others: offset from lane centre λ | 0.375 m | UN R157 Annex 3 (lateral wandering), as in T024 |
| Others: lateral speed v_lat | 0.31 m/s | IEEE 2846 / UniD (Certad et al. 2023), as in T024 |
| Ego initial errors | 0.2 m, 0.05 rad | current config (unchanged assumptions) |

Not confirmed (paywalled or absent): Donges 1978 journal values, MacAdam 1981, Salvucci & Gray 2004,
Snider's tuned k and actuator values. L_min = 3 m for human drivers is an explicit assumption.

## Model (b), for review
Lateral offset e from the lane centre, in arc length s, pure pursuit with lookahead L, small angles:
e'' + (2/L) e' + (2/L²) e = 0. Damping ratio 1/√2, independent of speed. With x = s/L:
e(s) = e^{−x} (e0 cos x + (e0 + L θ0) sin x).
- Initial set: |e0| ≤ λ (lateral wandering, UN R157 Annex 3: 0.375 m); |θ0| ≤ θ_m = asin(v_lat / v)
  (lateral speed relative to the lane, IEEE 2846 / UniD: 0.31 m/s).
- The sideways move relative to the lane, |e(s) − e0| ≤ λ |e^{−x}(cos x + sin x) − 1| + θ_m L e^{−x} |sin x|,
  is bounded: at most 1.043 λ + 0.322 θ_m L.
- **Without a map** the lane's direction is known only to ε_ψ + θ_m, so the region still drifts by
  sin(ε_ψ + θ_m)·S⁺. **With a lane map** that drift is gone and only the bounded term remains.
- Both versions are also capped by the curvature limit, as D is in Proposition 3.

## Findings
All numbers come from `uv run python scripts/t025_tracker_models.py` (about 2 min 20 s; log in
`results/t025-trackers/run.log`). There are 1,005 plans from the recorded stand-in. Every row uses the
foreseeable set unless it says otherwise. Regression check: with ρ = 0.389 the prototype reproduces T024's H_r
on 100% of plans.

### 1. How much any ego tube can buy (bracket)
| | H = 0 | median | mean |
|---|---|---|---|
| Baseline (PDF): H | 52% | 0.00 | 0.72 |
| Baseline, constant tube ρ0 (q̄ = 0): H | 52% | 0.00 | 0.85 |
| Baseline, no tube: H | 49% | 0.04 | 0.88 |
| Revised H_r, ρ = 0.389 (T024) | 64% | 0.00 | 0.45 |
| Revised H_r, ρ = 0 (a perfect ego) | 56% | 0.00 | 0.55 |
| Revised H_r, Y + A3 + lane map, ρ = 0.389 | 34% | 1.00 | 1.06 |
| Revised H_r, Y + A3 + lane map, ρ = 0 | 24% | 1.30 | 1.28 |

- **The baseline does not move.** Its linear allowance ρ0 + q̄τ never caused H = 0. H = 0 is decided at τ = 0,
  where q̄τ is 0; the disks cause it (T024, Problem 1).
- **In the revised derivation**, even a perfect ego only moves H_r = 0 from 64% to 56%.

### 2. What makes H_r = 0 (diagnosis, ρ = 0.389)
The object whose region the fallback F_0 meets first. Percentages are shares of the 637 plans with H_r = 0. Each
fix column is the share of those plans that the T024 switch turns into H_r > 0.

| Cause | Share | Ego speed (median) | lane map | A3 | Y | b_e 8 m/s² |
|---|---|---|---|---|---|---|
| same-direction car beside / adjacent lane | 48% | 8.3 m/s | 40% | 48% | 0% | 44% |
| stopped vehicle | 19% | 7.8 m/s | 14% | 28% | 86% | 66% |
| lead car, same lane | 12% | 22.1 m/s | 0% | 0% | 0% | 89% |
| oncoming car | 11% | 4.5 m/s | 31% | 36% | 6% | 25% |
| pedestrian / rider | 9% | 6.8 m/s | 0% | 0% | 0% | 28% |

The "beside" cases that Y + A3 + lane map do not fix fall into two groups:
- **Highway clip ca823746:** the ego's path moves about 0.8 m towards a car 30 m ahead in the next lane. That is a
  lead that may brake at 10 m/s² while we brake at 4.
- **City clip 23958e60:** a car whose measured heading converges on our lane by about 2.5°. Our lane-map
  proxy still extrapolates a straight line along that heading; a real map would not.

### 3. (a) The ego follows the plan with pure pursuit
The tube is the worst case over the 5 initial errors (0.2 m, 0.05 rad), measured over [0, 6.4 s]:

| Controller | lateral peak p50 / p90 | lateral at 6.4 s, p50 | H_c = 0 / median | H_r = 0 / median |
|---|---|---|---|---|
| constant tube (T024) | 0.39 everywhere | 0.39 | 6% / 1.25 | 64% / 0.00 |
| k = 1.0 s (Snider), ideal steering | 0.29 / 0.51 | 0.02 | 7% / 1.30 | 64% / 0.00 |
| k = 1.0 s, Xu steering (0.2 s delay + 0.2 s lag) | 0.41 / 0.82 | 0.03 | 7% / 1.15 | 65% / 0.00 |
| MIT Talos (2.24·v, 3–12 m), Talos steering | 0.42 / 0.55 | 0.04 | 7% / 1.20 | 65% / 0.00 |
| Autoware (2.4·v, 4.35–15 m), Autoware steering | 0.54 / 2.86 | 0.16 | 7% / 1.15 | 66% / 0.00 |
| k = 0.46 s, Xu steering (unstable: negative control) | 2.1 / 7.9 | 1.41 | 7% / 1.10 | 67% / 0.00 |

- **The error does not accumulate:** it decays to a few centimetres. But it **peaks in the first second or two**,
  because correcting the initial heading error carries the car further off the path first. That is where H is
  decided, so the tube is *larger* there than the 0.389 m constant, and H gets slightly shorter.
- **Real steering delay and a short lookahead make it worse.** Autoware's 15 m lookahead cap at highway speed
  gives an effective k of 0.7 s and oscillation at p90. k = 0.46 s with a 0.2 s delay is unstable.
- Verified: on a straight path the simulation matches the linearised closed form. The overshoot from an offset
  is 4.3% (0.0086 m for 0.2 m), and the peak from a heading error is 0.322·θ0·L (0.160 against 0.161 m).

### 4. (b) Other drivers track their lane with pure pursuit
| | H_c = 0 / median | H_r = 0 / median |
|---|---|---|
| RSS lateral (T024 default) | 6% / 1.25 | 64% / 0.00 |
| PP lateral, T_p 1 s, no map | 7% / 0.55 | 80% / 0.00 |
| PP lateral, T_p 2 s, no map | 7% / 0.55 | 80% / 0.00 |
| RSS lateral, lane map | 5% / 1.80 | 47% / 0.10 |
| PP lateral, T_p 1 s, lane map | 13% / 0.85 | 69% / 0.00 |
| RSS lateral, lane map + Y | 5% / 2.05 | 38% / 0.60 |
| PP lateral, T_p 1 s, lane map + Y | 6% / 1.95 | 48% / 0.20 |

Scene E1 (prototype grid): with ε_ψ = 0.05, RSS gives 1.00 / 0.00 and PP gives 0.45 / 0.00 (T_p 1 s). With a lane
map both are capped.

**Pure pursuit is worse than RSS everywhere.**
- **Why:** the model needs the car's angle to its lane, θ_m = asin(v_lat / v). A lateral speed of 0.31 m/s is
  a small angle at 10 m/s but a large one at low speed, and at standstill any angle is possible. The modelled
  driver then steers into the lane across the whole region.
- **Diagnosis:** of the 219 plans where PP (lane map) gives H_r = 0 and RSS does not, 64% are limited by a
  stopped vehicle and 8% by one below 3 m/s.
- **The difference:** RSS assumes the heading line *is* the lane, which is the more optimistic structural
  assumption. Without a map, the drift sin(ε_ψ + θ_m)·S⁺ also grows faster than RSS's sin ε_ψ·S⁺.

### 5. Computation time (for the online system)
The first run took over 30 min.
- **Cause 1, a bug in the spike code:** the PP region lookup recomputed the running maximum over all objects once
  per object, so the cost grew with the square of the object count. Clip b4d979af has about 240 objects per
  plan, which made 1.3 s per plan.
- **Fix:** the bound depends only on x = s/L, so it is tabulated once (`G_*` tables) and looked up for all objects
  at once. That gives 33 ms per plan; it differs from the dense version by at most 2 mm and 0.001 rad.
- **Cause 2, a relevance filter (`relevant()`):** it drops objects whose region cannot reach the swept corridor
  within the checked window. H is identical with and without it (regression 100%).
- **The filter saves little on these clips.** Over a window of about 6.5 s, a foreseeable car may accelerate
  from far away into the corridor.
- **Worst plan (240 objects), unoptimised Python:** about 25 ms with RSS and about 45 ms with PP. The whole run
  now takes 2 min 20 s.

## Answer
**Neither tracker model helps H on our clips. The reasons are structural, so they would not change with tuning.**

**(a) Ego.** Pure pursuit does stop the error from accumulating: it decays to centimetres, which settles
T024's Problem 3 in principle. But the baseline's H = 0 was never caused by that growth, and in the revised
derivation the ego tube is worth at most 64% → 56% of H_r = 0 even with a perfect ego. A realistic pure-pursuit
tube peaks early (0.4–0.55 m) exactly where H is decided, so it is slightly *worse* than the 0.389 m constant.

**(b) Other drivers.** A tracker needs to know where their lane is. Without a map, our heading-estimate error
dominates. With the lane-map proxy, slow and stopped cars, whose angle to the lane is unconstrained, make it worse
than RSS.

**What does move H_r:**
- **Assumption switches, all D1–D5 decisions in T024:** option Y, A3, a real lane map, and the fallback
  braking b_e.
- **A lead braking at 10 m/s²** while we brake at 4 can only be helped by harder fallback braking or larger gaps.

**Confidence:** high on (a) and on the diagnosis. Medium on (b): the linearised model and the lane-map proxy
are approximations, and the human L_min = 3 m is an assumption.

## Follow-ups
Nothing created. Proposed, for Ralph:
- Keep the constant tube (or the PP-derived peak) for the ego. When a controller exists, its tube should come
  from the controller's specification (T018, D6), and this simulation is the way to derive it.
- Do not replace RSS lateral with pure pursuit. Revisit tracker models for other drivers only with a real lane
  map: lane centre and direction known, so θ0 and e0 are observed rather than bounded.
- The computation fixes (tabulated envelopes, relevance filter) carry over to the `method: boxes` solver
  ticket.

## Consolidation on 2 December 2026
Delivered research/code/report scope is consolidated into main. Empirical object coverage and contact validation are tracked in E04/E05. The status records completion of this ticket's deliverables.
