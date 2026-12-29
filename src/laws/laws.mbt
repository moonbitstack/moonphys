///|
/// A valid 1D interval has `min_v <= max_v`.
pub fn law_aabb_ordered(
  min_v : Int32,
  max_v : Int32,
) -> Bool where {
  proof_require: min_v <= max_v,
  proof_ensure: res => res == true,
} {
  min_v <= max_v
}

///|
/// Penetration depth is never negative.
pub fn law_penetration_nonneg(
  pen : Int32,
) -> Bool where {
  proof_require: pen >= 0,
  proof_ensure: res => res == true,
} {
  pen >= 0
}

///|
/// Clamping any restitution input into `[0, 1000]` always lands inside `[0, 1000]`.
pub fn law_restitution_clamped(
  e : Int32,
) -> Int32 where {
  proof_ensure: res => res >= 0 && res <= 1000,
} {
  if e < 0 {
    0
  } else if e > 1000 {
    1000
  } else {
    e
  }
}

///|
/// Applying equal and opposite impulse `j` to two bodies preserves total momentum.
pub fn law_momentum_conserved(
  p1 : Int32,
  p2 : Int32,
  j : Int32,
) -> Bool where {
  proof_require: p1 >= -100000 &&
  p1 <= 100000 &&
  p2 >= -100000 &&
  p2 <= 100000 &&
  j >= -100000 &&
  j <= 100000,
  proof_ensure: res => res == true,
} {
  let p1_after = p1 - j
  let p2_after = p2 + j
  p1_after + p2_after == p1 + p2
}

///|
/// Two overlapping intervals satisfy the symmetric overlap test.
pub fn law_broadphase_overlap_sym(
  a_min : Int32,
  a_max : Int32,
  b_min : Int32,
  b_max : Int32,
) -> Bool where {
  proof_require: a_min <= a_max &&
  b_min <= b_max &&
  a_min <= b_max &&
  b_min <= a_max,
  proof_ensure: res => res == true,
} {
  b_min <= a_max && a_min <= b_max
}

///|
/// Collision layer compatibility check is symmetric between bodies A and B.
pub fn law_filter_mask_sym(
  g1_hits_m2 : Bool,
  g2_hits_m1 : Bool,
) -> Bool where {
  proof_ensure: res => res == true,
} {
  let ab = g1_hits_m2 && g2_hits_m1
  let ba = g2_hits_m1 && g1_hits_m2
  (ab && ba) || (!ab && !ba)
}

///|
/// Canonicalizing two distinct indices always produces `lo < hi`.
pub fn law_pair_canonical(
  a : Int32,
  b : Int32,
) -> Bool where {
  proof_require: a != b,
  proof_ensure: res => res == true,
} {
  let lo = if a < b { a } else { b }
  let hi = if a < b { b } else { a }
  lo < hi
}

///|
/// Subtracting one fixed timestep from an accumulator preserves `0 <= rem < dt`.
pub fn law_accum_remainder_bound(
  acc : Int32,
  dt : Int32,
) -> Int32 where {
  proof_require: dt > 0 && acc >= dt && acc < dt + dt,
  proof_ensure: res => res >= 0 && res < dt,
} {
  acc - dt
}

///|
/// Active body touching a sleeping body propagates wake state monotonically.
pub fn law_sleep_wake_closure(
  active_awake : Bool,
  other_awake : Bool,
) -> Bool where {
  proof_require: active_awake == true,
  proof_ensure: res => res == true,
} {
  active_awake || other_awake
}

///|
/// Sum of two non-negative inverse masses is always non-negative.
pub fn law_inv_mass_sum_nonneg(
  inv_a : Int32,
  inv_b : Int32,
) -> Int32 where {
  proof_require: inv_a >= 0 && inv_a <= 100000 && inv_b >= 0 && inv_b <= 100000,
  proof_ensure: res => res >= 0,
} {
  inv_a + inv_b
}

///|
/// Clamped Coulomb tangent impulse stays within `[-limit, limit]`.
pub fn law_friction_cone_bound(
  jt : Int32,
  limit : Int32,
) -> Int32 where {
  proof_require: limit >= 0,
  proof_ensure: res => res >= -limit && res <= limit,
} {
  if jt < -limit {
    -limit
  } else if jt > limit {
    limit
  } else {
    jt
  }
}

///|
/// XPBD scaled compliance numerator stays non-negative for valid compliance.
pub fn law_xpbd_compliance_nonneg(
  alpha : Int32,
  scale : Int32,
) -> Int32 where {
  proof_require: alpha >= 0 && alpha <= 1000 && scale >= 0 && scale <= 1000,
  proof_ensure: res => res >= 0,
} {
  alpha * scale
}
