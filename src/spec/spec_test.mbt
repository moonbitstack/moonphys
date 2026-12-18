///|
test "material defaults and custom fields" {
  let m = @spec.Material::default()
  assert_eq(m.restitution, 0.5)
  assert_eq(m.friction, 0.3)
}

///|
test "bvh broad phases report each overlapping pair once with i < j" {
  let a = @moonmath.Aabb2::new(
    @moonmath.Vec2::new(0.0, 0.0),
    @moonmath.Vec2::new(2.0, 2.0),
  )
  let b = @moonmath.Aabb2::new(
    @moonmath.Vec2::new(1.0, 1.0),
    @moonmath.Vec2::new(3.0, 3.0),
  )
  let far = @moonmath.Aabb2::new(
    @moonmath.Vec2::new(10.0, 10.0),
    @moonmath.Vec2::new(11.0, 11.0),
  )
  let bp = @spec.BvhBroadPhase2::new()
  let pairs = @spec.BroadPhase2::query_pairs(bp, [a, b, far])
  assert_eq(pairs.length(), 1)
  assert_eq(pairs[0], (0, 1))

  let a3 = @moonmath.Aabb3::new(
    @moonmath.Vec3::new(0.0, 0.0, 0.0),
    @moonmath.Vec3::new(1.0, 1.0, 1.0),
  )
  let b3 = @moonmath.Aabb3::new(
    @moonmath.Vec3::new(0.5, 0.5, 0.5),
    @moonmath.Vec3::new(2.0, 2.0, 2.0),
  )
  let bp3 = @spec.BvhBroadPhase3::new()
  let pairs3 = @spec.BroadPhase3::query_pairs(bp3, [a3, b3])
  assert_eq(pairs3.length(), 1)
  assert_eq(pairs3[0], (0, 1))
}
