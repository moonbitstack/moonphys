///|
struct OneWayUp {}

///|
impl @spec.ContactModify for OneWayUp with fn modify2(_self, c) {
  if c.ny < 0.0 {
    Some(c)
  } else {
    None
  }
}

///|
impl @spec.ContactModify for OneWayUp with fn modify3(_self, c) {
  Some(c)
}

///|
test "2d rotated box gjk, high-speed ccd, joints, queries, and rollback" {
  // Rotated Box2-Box2 SAT overlap
  let a = @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Box2(1.0, 1.0))
  a.rot = 0.7853981633974483
  let b = @p2d.Body2D::dynamic(1.8, 0.0, 1.0, @spec.Shape2D::Box2(1.0, 1.0))
  assert_true(@p2d.gjk2_intersect(a, b))
  assert_true(@p2d.collide_2d(0, 1, a, b) is Some(_))

  // High-speed bullet (500 m/s) vs thin wall (0.04m thick) at 60Hz
  let bullet = @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Circle(0.05))
  bullet.vx = 500.0
  let wall = @p2d.Body2D::static_body(4.0, 0.0, @spec.Shape2D::Box2(0.02, 5.0))
  match @p2d.toi_cast2(bullet, wall, 1.0 / 60.0) {
    Some(t) => assert_true(t > 0.0 && t < 1.0)
    None => assert_true(false)
  }

  // Raycast & Character2D move-and-slide
  let w = @p2d.World2D::new(gx=0.0, gy=0.0)
  let _ = w.add_body(
    @p2d.Body2D::static_body(0.0, -1.0, @spec.Shape2D::Box2(10.0, 0.5)),
  )
  let hero = w.add_body(
    @p2d.Body2D::kinematic(0.0, 0.2, @spec.Shape2D::Capsule2(0.3, 0.3)),
  )
  match
    w.raycast(0.0, 3.0, 0.0, -1.0, filter={
      mask: 0xFFFFFFFFU,
      exclude: hero,
      ignore_sensors: true,
    }) {
    Some(hit) => assert_true(hit.body == 0 && hit.t > 0.0)
    None => assert_true(false)
  }
  let ctrl = @p2d.Character2D::new(hero)
  ctrl.move_and_slide(w, 0.0, -0.5)
  assert_true(ctrl.grounded)
  assert_true(w.bodies[hero].y > 0.0)

  // Rope joint clamps max distance
  let wj = @p2d.World2D::new(gx=0.0, gy=0.0)
  let ja = wj.add_body(
    @p2d.Body2D::static_body(0.0, 0.0, @spec.Shape2D::Circle(0.1)),
  )
  let jb = wj.add_body(
    @p2d.Body2D::dynamic(5.0, 0.0, 1.0, @spec.Shape2D::Circle(0.1)),
  )
  wj.add_joint(@p2d.Joint2D::Rope(a=ja, b=jb, max_len=2.0))
  wj.step(1.0 / 60.0)
  assert_true(wj.bodies[jb].x <= 2.001)

  // Snapshot / restore bit-exact rollback
  let wr = @p2d.World2D::new(gx=0.0, gy=-9.8)
  let _ = wr.add_body(
    @p2d.Body2D::dynamic(0.0, 4.0, 1.0, @spec.Shape2D::Circle(0.5)),
  )
  for _i = 0; _i < 10; _i = _i + 1 {
    wr.step(1.0 / 60.0)
  }
  let snap = wr.snapshot()
  for _i = 0; _i < 20; _i = _i + 1 {
    wr.step(1.0 / 60.0)
  }
  let hash_a = wr.state_hash()
  wr.restore(snap)
  for _i = 0; _i < 20; _i = _i + 1 {
    wr.step(1.0 / 60.0)
  }
  assert_eq(wr.state_hash(), hash_a)

  // One-way contact modifier hook allows pass-through when normal points down
  let wm = @p2d.World2D::new(gx=0.0, gy=0.0)
  let p = wm.add_body(
    @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Circle(0.5)),
  )
  wm.bodies[p].vy = 2.0
  let _ = wm.add_body(
    @p2d.Body2D::static_body(0.0, 0.3, @spec.Shape2D::Box2(2.0, 0.2)),
  )
  let hook = OneWayUp::{ }
  wm.step_with_hooks(1.0 / 60.0, modifier=hook)
  assert_eq(wm.bodies[p].vy, 2.0)

  // Fixed accumulator returns alpha in [0, 1)
  let alpha = wm.step_accumulated(0.025)
  assert_true(alpha >= 0.0 && alpha < 1.0)
}
