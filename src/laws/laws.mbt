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
/// Restitution stays inside the closed interval `[0, 1]` once scaled by 1000.
pub fn law_restitution_clamped(
  e : Int32,
) -> Bool where {
  proof_require: e >= 0 && e <= 1000,
  proof_ensure: res => res == true,
} {
  e >= 0 && e <= 1000
}

///|
/// A two-body impulse exchange preserves total momentum.
pub fn law_momentum_conserved(
  p1_before : Int32,
  p2_before : Int32,
  p1_after : Int32,
  p2_after : Int32,
) -> Bool where {
  proof_require: p1_before + p2_before == p1_after + p2_after,
  proof_ensure: res => res == true,
} {
  p1_before + p2_before == p1_after + p2_after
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
