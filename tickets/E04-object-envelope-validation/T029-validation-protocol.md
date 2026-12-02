# T029 — Object-envelope validation protocol

**Type:** Decision
**Epic:** E04
**Status:** todo
**Depends on:** T024, T025, T028

## Goal
Define what evidence would justify using the vehicle-motion assumptions in a stated driving domain.

## Deliverables
- A versioned protocol identifying the existing five clips as development data and a disjoint evaluation cohort grouped by drive where metadata permits.
- Eligibility rules for observations, missing velocity, followers, label gaps, truncated tracks and suspected ego self-labels.
- A frozen comparison of heading-line/RSS-inspired envelopes and turning-capable envelopes, with identical inputs. Record switches and uncertainty bounds.
- Primary metrics covering full-body containment, first exit time, spatial excess and simultaneous containment through each horizon. Give denominators, missing-truth counts and breakdowns by manoeuvre, class, speed and distance.
- An assessment table for initial-estimate error, longitudinal bounds, lateral response, changing heading and label quality. Multiple possible causes can coexist.
- A proposed tolerable violation rate, confidence level, required independent exposure and numerical tolerances, justified for the intended research claim. Record unresolved targets explicitly before the confirmatory run.
- Development diagnostics may propose model changes. Freeze the model before evaluating the held-out cohort and record every revision and evaluation exposure.

## Acceptance criteria
- [ ] The protocol distinguishes a conditional model claim from empirical coverage and deployment readiness.
- [ ] Confidence calculations use independent encounters or clip/drive clusters. Overlapping origins and trajectory samples retain their dependence.
- [ ] Straight motion, curves, cut-ins, lane changes, turns and newly observed vehicles have explicit coverage in the evaluation plan.
- [ ] A higher H alone cannot satisfy the acceptance criteria.
- [ ] The 0.3 m position, 0.5 m/s speed and 0.05 rad heading bounds are identified as assumptions requiring checks.

## Outcome
Pending implementation and evidence.
