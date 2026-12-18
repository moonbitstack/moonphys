///|
fn near(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "gjk_sphere_box boundaries and misses" {
  assert_true(
    @p3d.gjk_sphere_box(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0),
  )
  assert_false(
    @p3d.gjk_sphere_box(3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0),
  )
  // Touching exactly at a face counts as a hit.
  assert_true(
    @p3d.gjk_sphere_box(2.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0),
  )
  assert_true(
    @p3d.gjk_sphere_box(0.0, 0.0, 8.0, 0.5, 0.0, 0.0, 8.0, 1.0, 1.0, 0.5),
  )
}

///|
test "raycast sphere inside, miss and behind-origin cases" {
  match @p3d.raycast_sphere(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0) {
    Some(t) => assert_eq(t, 0.0)
    None => assert_true(false)
  }
  match @p3d.raycast_sphere(5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0) {
    Some(_) => assert_true(false)
    None => assert_true(true)
  }
  match @p3d.raycast_sphere(0.0, 3.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0) {
    Some(_) => assert_true(false)
    None => assert_true(true)
  }
  match @p3d.raycast_sphere(0.0, 0.0, -4.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0) {
    Some(t) => assert_true(near(t, 1.5, 1.0e-6))
    None => assert_true(false)
  }
}

///|
test "3d sphere rebounds from a static box floor when the sphere is listed first" {
  let mat = @spec.Material::default()
  let w = @p3d.World3D::new(gx=0.0, gy=-10.0, gz=0.0)
  let ball = @p3d.Body3D::dynamic(
    0.0,
    1.02,
    0.0,
    1.0,
    @spec.Shape3D::Sphere(0.5),
    material=mat,
  )
  let floor = @p3d.Body3D::static_body(
    0.0,
    0.0,
    0.0,
    @spec.Shape3D::Box3(10.0, 0.5, 10.0),
    material=mat,
  )
  let ib = w.add_body(ball)
  let _ = w.add_body(floor)
  w.bodies[ib].vy = -4.0
  let mut peak_vy = -100.0
  for _i = 0; _i < 20; _i = _i + 1 {
    w.step(1.0 / 60.0)
    if w.bodies[ib].vy > peak_vy {
      peak_vy = w.bodies[ib].vy
    }
  }
  // Floor top is y = 0.5 and the sphere radius is 0.5, so the centre stays
  // above the surface and the rebound turns the vertical velocity upward.
  assert_true(w.bodies[ib].y >= 0.99)
  assert_true(peak_vy > 0.0)
  assert_eq(w.bodies[1].y, 0.0)
}

///|
test "3d box-sphere contact resolves with sphere before box" {
  let mat = @spec.Material::default()
  let w = @p3d.World3D::new(gx=0.0, gy=0.0, gz=0.0)
  let ball = @p3d.Body3D::dynamic(
    2.4,
    0.0,
    0.0,
    1.0,
    @spec.Shape3D::Sphere(0.5),
    material=mat,
  )
  ball.vx = -1.0
  let ib = w.add_body(ball)
  let _ = w.add_body(
    @p3d.Body3D::static_body(
      0.0,
      0.0,
      0.0,
      @spec.Shape3D::Box3(2.0, 2.0, 2.0),
      material=mat,
    ),
  )
  w.step(1.0 / 60.0)
  assert_true(w.bodies[ib].x > 2.0)
  assert_true(w.bodies[ib].vx > -1.0)
}
