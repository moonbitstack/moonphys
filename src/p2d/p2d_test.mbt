///|
fn close_to(a : Double, b : Double, tol : Double) -> Bool {
  let d = if a < b { b - a } else { a - b }
  d <= tol
}

///|
test "toi edge cases: touching, separating, parallel and out of range" {
  // Already overlapping circles report an immediate impact.
  match
    @p2d.toi_circle_circle(
      0.0, 0.0, 0.0, 0.0, 1.0, 0.5, 0.0, 0.0, 0.0, 1.0, 1.0,
    ) {
    Some(t) => assert_eq(t, 0.0)
    None => assert_true(false)
  }
  // Receding circles never meet in the future.
  match
    @p2d.toi_circle_circle(
      0.0, 0.0, -5.0, 0.0, 0.5, 3.0, 0.0, 5.0, 0.0, 0.5, 1.0,
    ) {
    Some(_) => assert_true(false)
    None => assert_true(true)
  }
  // Circles moving in parallel never touch.
  match
    @p2d.toi_circle_circle(
      0.0, 0.0, 10.0, 0.0, 0.5, 0.0, 3.0, 10.0, 0.0, 0.5, 1.0,
    ) {
    Some(_) => assert_true(false)
    None => assert_true(true)
  }
  // A miss beyond the timestep returns None.
  match
    @p2d.toi_circle_circle(
      0.0, 0.0, 1.0, 0.0, 0.5, 5.0, 0.0, 0.0, 0.0, 0.5, 1.0,
    ) {
    Some(_) => assert_true(false)
    None => assert_true(true)
  }
}

///|
test "static bodies ignore gravity and kinematic bodies move by velocity" {
  let w = @p2d.World2D::new(gx=0.0, gy=-10.0)
  let ground = @p2d.Body2D::static_body(
    0.0,
    0.0,
    @spec.Shape2D::Box2(10.0, 1.0),
  )
  let bob = @p2d.Body2D::dynamic(50.0, 5.0, 1.0, @spec.Shape2D::Circle(0.5))
  let _ = w.add_body(ground)
  let ib = w.add_body(bob)
  w.bodies[ib].vx = 2.0
  for _i = 0; _i < 10; _i = _i + 1 {
    w.step(0.1)
  }
  assert_eq(w.bodies[0].x, 0.0)
  assert_eq(w.bodies[0].y, 0.0)
  assert_true(w.bodies[ib].x > 50.0)
  assert_true(w.bodies[ib].vy < 0.0)
}

///|
test "distance joint pulls an offset body back toward its rest length" {
  let w = @p2d.World2D::new(gx=0.0, gy=0.0)
  let anchor = @p2d.Body2D::static_body(0.0, 0.0, @spec.Shape2D::Circle(0.2))
  let bob = @p2d.Body2D::dynamic(2.0, 0.0, 1.0, @spec.Shape2D::Circle(0.2))
  let ia = w.add_body(anchor)
  let ib = w.add_body(bob)
  w.add_distance_joint(ia, ib, 1.0, stiffness=1.0)
  w.step(1.0 / 60.0)
  // The body starts 1.0 beyond its rest length; a full-stiffness correction
  // moves it onto the rest circle.
  assert_true(w.bodies[ib].x < 2.0)
  assert_true(close_to(w.bodies[ib].x, 1.0, 1.0e-9))
  assert_eq(w.bodies[ia].x, 0.0)
}

///|
test "box-circle collision resolves when the box is first" {
  let m = @spec.Material::default()
  let make = () => {
    let w = @p2d.World2D::new(gx=0.0, gy=0.0)
    let box = @p2d.Body2D::static_body(
      0.0,
      0.0,
      @spec.Shape2D::Box2(1.0, 1.0),
      material=m,
    )
    let ball = @p2d.Body2D::dynamic(
      1.2,
      0.0,
      1.0,
      @spec.Shape2D::Circle(0.5),
      material=m,
    )
    ball.vx = -1.0
    let i_box = w.add_body(box)
    let i_ball = w.add_body(ball)
    (w, i_box, i_ball)
  }
  let (w_a, _, ball_a) = make()
  w_a.step(1.0 / 60.0)
  assert_true(w_a.bodies[ball_a].vx > -1.0)
  assert_true(w_a.bodies[ball_a].x > 0.0)
}

///|
test "state hash distinguishes different worlds and repeats identically" {
  let make = (x : Double) => {
    let w = @p2d.World2D::new(gx=0.0, gy=0.0)
    let _ = w.add_body(
      @p2d.Body2D::dynamic(x, 0.0, 1.0, @spec.Shape2D::Circle(0.5)),
    )
    w
  }
  let w1 = make(0.0)
  let w2 = make(0.0)
  let w3 = make(1.0)
  assert_eq(w1.state_hash(), w2.state_hash())
  assert_true(w1.state_hash() != w3.state_hash())
}
