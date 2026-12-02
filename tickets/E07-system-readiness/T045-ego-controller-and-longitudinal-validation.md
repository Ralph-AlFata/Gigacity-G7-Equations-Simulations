# T045 — Validate the ego tube with the intended controller and longitudinal model

**Type:** Task
**Epic:** E07
**Status:** todo
**Depends on:** T028, T033

## Goal
Replace stand-in ego assumptions with specifications and experiments for the controller intended to execute Alpamayo plans.

## Specification
- Record actual lateral/speed controllers, actuator limits, delay, lag and control timestep.
- Establish localisation and odometry error bounds and their temporal structure from the available system specification or dedicated measurements.
- Derive a longitudinal tracking module to replace the assumed 0.2 m translation allowance.
- Check the path-frame and body-yaw relationship and propagate tracking errors to the footprint used for contact checking.
- Assess saturation, rapid curvature changes, low speed and the stated no-slip domain.
- Run controller-in-loop nonlinear experiments with adverse disturbances and document coverage and remaining nonlinear-margin uncertainty.
- Keep the existing stand-in controller as a reproducible comparison.

## Acceptance criteria
- [ ] Every controller/disturbance parameter has a source or explicit unresolved assumption.
- [ ] Both along-track and lateral body deviations are evaluated.
- [ ] Report simulation coverage and limits without extending it to untested hardware.
- [ ] A controller specification that remains unavailable is recorded as a concrete blocker for this ticket.

## Outcome
Pending implementation and evidence.
