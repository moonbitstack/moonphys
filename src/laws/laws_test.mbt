// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
test "phys law invariants" {
  assert_true(@laws.law_aabb_ordered(-2, 5))
  assert_true(@laws.law_penetration_nonneg(0))
  assert_eq(@laws.law_restitution_clamped(-5), 0)
  assert_eq(@laws.law_restitution_clamped(500), 500)
  assert_eq(@laws.law_restitution_clamped(2000), 1000)
  assert_true(@laws.law_momentum_conserved(3, 7, 4))
  assert_true(@laws.law_broadphase_overlap_sym(0, 5, 3, 8))
  assert_true(@laws.law_filter_mask_sym(true, false))
  assert_true(@laws.law_pair_canonical(7, 2))
  assert_eq(@laws.law_accum_remainder_bound(25, 16), 9)
  assert_true(@laws.law_sleep_wake_closure(true, false))
  assert_eq(@laws.law_inv_mass_sum_nonneg(10, 20), 30)
  assert_eq(@laws.law_friction_cone_bound(-50, 20), -20)
  assert_eq(@laws.law_xpbd_compliance_nonneg(4, 100), 400)
}
