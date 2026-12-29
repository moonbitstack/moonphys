///|
fn approx_eq(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "2d elastic collision matches analytical momentum exchange" {
  let w = @moonphys.world2d(gx=0.0, gy=0.0)
  let mat = @moonphys.new_material(restitution=1.0, friction=0.0)
  let b1 = @p2d.Body2D::dynamic(
    0.0,
    0.0,
    1.0,
    @spec.Shape2D::Circle(0.5),
    material=mat,
  )
  b1.vx = 2.0
  let b2 = @p2d.Body2D::dynamic(
    0.95,
    0.0,
    1.0,
    @spec.Shape2D::Circle(0.5),
    material=mat,
  )
  let i1 = w.add_body(b1)
  let i2 = w.add_body(b2)
  w.step(1.0 / 60.0)
  assert_true(approx_eq(w.bodies[i1].vx, 0.0, 1.0e-6))
  assert_true(approx_eq(w.bodies[i2].vx, 2.0, 1.0e-6))
}

///|
test "2d ccd, distance joint and deterministic state hash" {
  let toi = @p2d.toi_circle_circle(
    0.0, 0.0, 10.0, 0.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.5, 0.2,
  )
  match toi {
    Some(t) => assert_true(approx_eq(t, 0.5, 1.0e-6))
    None => assert_true(false)
  }

  let w1 = @moonphys.world2d(gx=0.0, gy=-10.0)
  let a1 = @p2d.Body2D::static_body(0.0, 5.0, @spec.Shape2D::Circle(0.2))
  let b1 = @p2d.Body2D::dynamic(1.0, 5.0, 1.0, @spec.Shape2D::Circle(0.2))
  let ia1 = w1.add_body(a1)
  let ib1 = w1.add_body(b1)
  w1.add_distance_joint(ia1, ib1, 1.0)

  let w2 = @moonphys.world2d(gx=0.0, gy=-10.0)
  let a2 = @p2d.Body2D::static_body(0.0, 5.0, @spec.Shape2D::Circle(0.2))
  let b2 = @p2d.Body2D::dynamic(1.0, 5.0, 1.0, @spec.Shape2D::Circle(0.2))
  let ia2 = w2.add_body(a2)
  let ib2 = w2.add_body(b2)
  w2.add_distance_joint(ia2, ib2, 1.0)

  for _i = 0; _i < 30; _i = _i + 1 {
    w1.step(1.0 / 60.0)
    w2.step(1.0 / 60.0)
  }
  assert_eq(w1.state_hash(), w2.state_hash())
}

///|
test "3d free-fall, bounce, gjk and raycast" {
  let w = @moonphys.world3d(gx=0.0, gy=-10.0, gz=0.0)
  let mat = @moonphys.new_material(restitution=0.8, friction=0.1)
  let floor = @p3d.Body3D::static_body(
    0.0,
    -0.5,
    0.0,
    @spec.Shape3D::Box3(10.0, 0.5, 10.0),
    material=mat,
  )
  let ball = @p3d.Body3D::dynamic(
    0.0,
    5.0,
    0.0,
    1.0,
    @spec.Shape3D::Sphere(0.5),
    material=mat,
  )
  let _ = w.add_body(floor)
  let ib = w.add_body(ball)
  for _i = 0; _i < 60; _i = _i + 1 {
    w.step(1.0 / 60.0)
  }
  // Ball starts at y=5.0 (r=0.5), hits static Box3 floor top (y=0.0) and bounces upward
  assert_true(w.bodies[ib].y < 5.0)
  assert_true(w.bodies[ib].y >= 0.45)
  assert_true(w.bodies[ib].vy > 0.0)

  assert_true(
    @p3d.gjk_sphere_box(0.0, 0.0, 0.0, 1.0, 1.5, 0.0, 0.0, 1.0, 1.0, 1.0),
  )
  match @p3d.raycast_sphere(0.0, 0.0, -5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0) {
    Some(t) => assert_true(approx_eq(t, 4.0, 1.0e-6))
    None => assert_true(false)
  }
}
