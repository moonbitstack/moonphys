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

///|
test "collision filter symmetry and mass props" {
  let f1 = @spec.CollisionFilter::{ group: 0b01U, mask: 0b10U, }
  let f2 = @spec.CollisionFilter::{ group: 0b10U, mask: 0b01U, }
  let f3 = @spec.CollisionFilter::{ group: 0b100U, mask: 0b100U, }
  assert_true(f1.allows(f2))
  assert_true(f2.allows(f1))
  assert_false(f1.allows(f3))

  let mp2 = @spec.mass_props2(@spec.Shape2D::Circle(2.0), 3.0)
  assert_eq(mp2.inertia, 6.0)
  let mp3 = @spec.mass_props3(@spec.Shape3D::Sphere(2.0), 5.0)
  assert_eq(mp3.ix, 8.0)
  assert_eq(mp3.iy, 8.0)
  assert_eq(mp3.iz, 8.0)
}

///|
test "dynamic tree incremental updates and parity" {
  let t2 = @spec.DynamicTree2::new(margin=0.5)
  let p0 = t2.insert(
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(0.0, 0.0),
      @moonmath.Vec2::new(1.0, 1.0),
    ),
  )
  let _ = t2.insert(
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(0.5, 0.5),
      @moonmath.Vec2::new(1.5, 1.5),
    ),
  )
  assert_eq(t2.pairs(), [(0, 1)])
  let expanded_small = t2.update(
    p0,
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(0.1, 0.1),
      @moonmath.Vec2::new(1.1, 1.1),
    ),
  )
  assert_false(expanded_small)
  let expanded_big = t2.update(
    p0,
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(10.0, 10.0),
      @moonmath.Vec2::new(11.0, 11.0),
    ),
  )
  assert_true(expanded_big)
  assert_eq(t2.pairs().length(), 0)

  let t3 = @spec.DynamicTree3::new(margin=0.5)
  let _ = t3.insert(
    @moonmath.Aabb3::new(
      @moonmath.Vec3::new(0.0, 0.0, 0.0),
      @moonmath.Vec3::new(1.0, 1.0, 1.0),
    ),
  )
  let q1 = t3.insert(
    @moonmath.Aabb3::new(
      @moonmath.Vec3::new(0.5, 0.5, 0.5),
      @moonmath.Vec3::new(1.5, 1.5, 1.5),
    ),
  )
  assert_eq(t3.pairs(), [(0, 1)])
  t3.remove(q1)
  assert_eq(t3.pairs().length(), 0)
}

///|
test "solver config resolve, soft constraint, and limit check" {
  let cfg = @spec.SolverConfig::resolve(vel_iters=12, max_bodies=2)
  assert_eq(cfg.vel_iters, 12)
  assert_eq(cfg.max_bodies, 2)
  let (ms, imp, bias) = @spec.soft_constraint(cfg.hertz, cfg.zeta, cfg.dt)
  assert_true(ms > 0.0 && ms < 1.0)
  assert_true(imp > 0.0 && imp < 1.0)
  assert_true(bias > 0.0)
  let ok = try {
    cfg.check_body_limit(2)
    false
  } catch {
    @spec.PhysError::LimitExceeded(_) => true
    _ => false
  }
  assert_true(ok)
}
