# Reducing object-envelope failures

## Research plan

The development experiment compares two repairs to the turning rectangle and a Cartesian acceleration envelope. Configuration is frozen in `configs/object_coverage_revision_v1.json` before the coverage sweep. It reuses the five development clips, all original origin exclusions, full-body containment and truth-censoring rules. The 20 reserved clips remain available for subsequent evaluation.

The primary comparison is joint containment through two seconds, with region area reported alongside failures. We also retain every original horizon through 6.4 seconds, per-clip outcomes and the previously reviewed counterexamples. Selection on these development outcomes requires subsequent independent evaluation.

## Research basis

SPOT propagates sets of possible initial states under bounded dynamics, including measurement uncertainty and road constraints. This motivates using both components of initial velocity and explicit uncertainty sets. Our experiment implements a simple acceleration abstraction using the existing disk machinery. Road-constrained SPOT prediction would require an additional map interface. [Koschi and Althoff, SPOT](https://archive.air.in.tum.de/2018/Main/Publications/Koschi2017a.pdf)

Reachability calibration combines learned prediction, uncertainty calibration and dynamical reachability. Its results motivate measuring region size jointly with miscoverage. Calibrated probabilistic claims would require a defined calibration stream and dependence assumptions. The current sweep measures development outcomes under investigator-selected parameters. [Muthali et al., Multi-Agent Reachability Calibration](https://arxiv.org/html/2304.00432v2)

Adaptive conformal motion planning updates multistep uncertainty using delayed observations. This is a possible later layer once a real prediction and observation stream is available. It cannot supply an immediate independent validation claim from the existing development clips. [Dixit et al., Adaptive Conformal Prediction](https://arxiv.org/abs/2212.00278)

## Candidate definitions

`lateral_turn` retains the foreseeable turning envelope and adds `abs(v_lateral) * t` to its lateral half-width. This isolates the effect of the previously discarded measured lateral velocity.

`state_turn` also expands the lower longitudinal boundary by `eps_v * t + 0.5 * reverse_time²`, with `reverse_time = max(0, t - max(abs(v_longitudinal) - eps_v, 0)/10)`. The additional reverse acceleration is 1 m/s². These are development allowances. They retain every state in the original envelope, and their parameters require empirical scrutiny.

`acceleration_ball` predicts a center at `p_hat + v_hat * t` and a radius `half_diagonal + eps_p + eps_v*t + 0.5*a*t²`. It intersects this disk with a second disk centered at the origin with radius `half_diagonal + eps_p + 50*t`. Both measured velocity components enter the prediction. The norm of Cartesian acceleration is bounded by `a`, the norm of initial velocity error by `eps_v`, and center position error by `eps_p`. These imply containment by integrating acceleration twice and applying the triangle inequality. The initial half-diagonal contains all body orientations if future dimensions remain within that radius.

The acceleration ball permits immediate turns, signed motion and reversal. It uses no route intent. Its acceleration norm includes braking and centripetal acceleration. A 3.5 m/s² value is a restrictive development hypothesis, especially during hard braking. We test 3.5, 5 and 10 m/s². At 3.5 we test velocity uncertainty 0.5, 1 and 2 m/s, and at 5 we also test 1 m/s. Position uncertainty remains 0.3 m. Constant dimensions, speed and error bounds remain assumptions.

Disk area reported by the existing evaluator is an upper bound on the intersection area. At two seconds the speed disk usually contains the acceleration disk, making that value exact. The collision API retains its existing conservative disk-intersection test.

## Snapshot audit

`python -m horizon_pipeline.validation.snapshot_audit --out results/t048-snapshot-audit-v2` records the original timestamps and past-only raw secant velocities over 0.1, 0.3, 0.5 and 1 seconds. Every eligible vehicle origin lies between raw sightings. Scene-grid state estimation therefore uses a later raw sighting even though differentiation uses past grid ticks. Offline labels and ego poses remain reconstructed inputs.

All 58,883 vehicle origins were audited. A raw 0.1-second secant is available at 58,555 origins. Its velocity difference from the scene estimate has median 0.036 m/s and 99th percentile 0.904 m/s. The corresponding extrapolated center difference has median 0.0027 m and 99th percentile 0.082 m. These differences quantify estimator sensitivity. They do not identify independent perception error.

The first command attempt used a nonexistent object timestamp column and produced no evidence. The corrected audit obtains the timestamp from the ego grid. The successful output is `results/t048-snapshot-audit-v2`.

## Development outcome

Coverage sweep pending. T048 and T049 remain in progress until the diagnostics and revision assessment are recorded.
