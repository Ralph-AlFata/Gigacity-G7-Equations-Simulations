import Verification

/-! Prints the axioms each main theorem depends on. Only Lean's three standard axioms (`propext`,
`Classical.choice`, `Quot.sound`) should appear: no `sorryAx`, no added assumptions.
Run: `lake env lean Verification/Audit.lean`. -/

#print axioms Horizon.chord
#print axioms Horizon.ego_body
#print axioms Horizon.baseline_allowance
#print axioms Horizon.inflate_meet_iff
#print axioms Horizon.object_taylor
#print axioms Horizon.stopping_distance
#print axioms Horizon.lane_projection
#print axioms Horizon.curvature_cap
#print axioms Horizon.curvature_cap_tight
#print axioms Horizon.hc_guarantee
#print axioms Horizon.following_clear
#print axioms Horizon.following_contact
#print axioms Horizon.pp_circle
#print axioms Horizon.pp_solution
#print axioms Horizon.pp_overshoot
#print axioms Horizon.pp_peak
#print axioms Horizon.rule_of_three
#print axioms Horizon.Checkpoints.e1_contact_horizon
#print axioms Horizon.Checkpoints.rho_bounds
#print axioms Horizon.zonotope_step
#print axioms Horizon.zonotope_abs_le
#print axioms Horizon.zonotope_extent_attained
