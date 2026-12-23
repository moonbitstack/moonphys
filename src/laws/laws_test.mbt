// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
test "phys law invariants" {
  assert_true(@laws.law_aabb_ordered(-2, 5))
  assert_true(@laws.law_penetration_nonneg(0))
  assert_true(@laws.law_restitution_clamped(500))
  assert_true(@laws.law_momentum_conserved(3, 7, 4, 6))
  assert_true(@laws.law_broadphase_overlap_sym(0, 5, 3, 8))
}
