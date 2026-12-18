///|
fn main {
  // 1. First 2D world
  let world = @moonphys.world2d(gx=0.0, gy=-9.80665)
  let ground = @p2d.Body2D::static_body(
    0.0,
    -0.5,
    @spec.Shape2D::Box2(6.0, 0.5),
  )
  let ball = @p2d.Body2D::dynamic(0.0, 3.0, 1.0, @spec.Shape2D::Circle(0.5))
  let ground_id = world.add_body(ground)
  let ball_id = world.add_body(ball)
  for _i = 0; _i < 120; _i = _i + 1 {
    world.step(1.0 / 60.0)
  }
  println(
    "ground_id = " +
    ground_id.to_string() +
    " · ball_id = " +
    ball_id.to_string(),
  )
  println("ball.y = " + world.bodies[ball_id].y.to_string())
  println("ball.vy = " + world.bodies[ball_id].vy.to_string())
  println("state_hash = " + world.state_hash().to_string())

  // 2. Broadphase
  let boxes = [
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(0.0, 0.0),
      @moonmath.Vec2::new(2.0, 2.0),
    ),
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(1.0, 1.0),
      @moonmath.Vec2::new(3.0, 3.0),
    ),
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(8.0, 8.0),
      @moonmath.Vec2::new(9.0, 9.0),
    ),
  ]
  let bp = @spec.BvhBroadPhase2::new()
  let pairs = @spec.BroadPhase2::query_pairs(bp, boxes)
  println(
    "pairs = [(" + pairs[0].0.to_string() + ", " + pairs[0].1.to_string() + ")]",
  )

  // 3. Materials and elastic exchange
  let yard = @moonphys.world2d(gx=0.0, gy=0.0)
  let elastic = @moonphys.new_material(restitution=1.0, friction=0.0)
  let striker = @p2d.Body2D::dynamic(
    0.0,
    0.0,
    1.0,
    @spec.Shape2D::Circle(0.5),
    material=elastic,
  )
  striker.vx = 2.0
  let target = @p2d.Body2D::dynamic(
    0.95,
    0.0,
    1.0,
    @spec.Shape2D::Circle(0.5),
    material=elastic,
  )
  let striker_id = yard.add_body(striker)
  let target_id = yard.add_body(target)
  yard.step(1.0 / 60.0)
  println(
    "striker.vx = " +
    yard.bodies[striker_id].vx.to_string() +
    " · target.vx = " +
    yard.bodies[target_id].vx.to_string(),
  )

  // 4. Joint
  let pendulum = @moonphys.world2d(gx=0.0, gy=0.0)
  let pin = pendulum.add_body(
    @p2d.Body2D::static_body(0.0, 0.0, @spec.Shape2D::Circle(0.1)),
  )
  let bob = pendulum.add_body(
    @p2d.Body2D::dynamic(2.0, 0.0, 1.0, @spec.Shape2D::Circle(0.2)),
  )
  pendulum.add_distance_joint(pin, bob, 1.0, stiffness=0.5)
  pendulum.step(1.0 / 60.0)
  println("bob.x = " + pendulum.bodies[bob].x.to_string())

  // 5. CCD
  let hit = @p2d.toi_circle_circle(
    0.0, 0.0, 10.0, 0.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.5, 0.2,
  )
  match hit {
    Some(t) => println("hit = Some(" + t.to_string() + ")")
    None => println("hit = None")
  }
  let miss = @p2d.toi_circle_circle(
    0.0, 0.0, -5.0, 0.0, 0.5, 3.0, 0.0, 5.0, 0.0, 0.5, 1.0,
  )
  match miss {
    Some(t) => println("miss = Some(" + t.to_string() + ")")
    None => println("miss = None")
  }

  // 6. 3D
  let space = @moonphys.world3d(gx=0.0, gy=0.0, gz=0.0)
  let a = @p3d.Body3D::dynamic(0.0, 0.0, 0.0, 1.0, @spec.Shape3D::Sphere(0.5))
  let b = @p3d.Body3D::dynamic(0.95, 0.0, 0.0, 1.0, @spec.Shape3D::Sphere(0.5))
  a.vx = 2.0
  let ia = space.add_body(a)
  let ib = space.add_body(b)
  space.step(1.0 / 60.0)
  println(
    "a.vx = " +
    space.bodies[ia].vx.to_string() +
    " · b.vx = " +
    space.bodies[ib].vx.to_string(),
  )
  let overlap = @p3d.gjk_sphere_box(
    2.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0,
  )
  println("overlap = " + overlap.to_string())
  let ray = @p3d.raycast_sphere(
    0.0, 0.0, -5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0,
  )
  match ray {
    Some(t) => println("ray = Some(" + t.to_string() + ")")
    None => println("ray = None")
  }

  // 7. Parallel
  let fleet = @moonphys.world2d(gx=0.5, gy=-9.8)
  for i in 0..<32 {
    ignore(
      fleet.add_body(
        @p2d.Body2D::dynamic(
          i.to_double(),
          0.0,
          (i % 4 + 1).to_double(),
          @spec.Shape2D::Circle(0.5),
        ),
      ),
    )
  }
  let serial = @moonphys.world2d(gx=0.5, gy=-9.8)
  for i in 0..<32 {
    ignore(
      serial.add_body(
        @p2d.Body2D::dynamic(
          i.to_double(),
          0.0,
          (i % 4 + 1).to_double(),
          @spec.Shape2D::Circle(0.5),
        ),
      ),
    )
  }
  for body in serial.bodies {
    body.vx += 0.5 * 0.016
    body.vy += -9.8 * 0.016
    body.x += body.vx * 0.016
    body.y += body.vy * 0.016
  }
  fleet.integrate_parallel(
    0.016,
    schedule=@par.ParSchedule::WorkStealing,
    grain=4,
  )
  println(
    "parallel_match = " +
    (fleet.state_hash() == serial.state_hash()).to_string(),
  )
  let energy = fleet.kinetic_energy_det(workers=4)
  println("energy = " + energy.to_string())

  // 8. Receipt
  let receipt_a = @moonphys.world2d(gx=0.0, gy=0.0)
  let receipt_b = @moonphys.world2d(gx=0.0, gy=0.0)
  let receipt_c = @moonphys.world2d(gx=0.0, gy=0.0)
  let _ = receipt_a.add_body(
    @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Circle(0.5)),
  )
  let _ = receipt_b.add_body(
    @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Circle(0.5)),
  )
  let _ = receipt_c.add_body(
    @p2d.Body2D::dynamic(1.0, 0.0, 1.0, @spec.Shape2D::Circle(0.5)),
  )
  println("receipt_a.state_hash() = " + receipt_a.state_hash().to_string())
  println(
    "receipt_a == receipt_b → " +
    (receipt_a.state_hash() == receipt_b.state_hash()).to_string(),
  )
  println(
    "receipt_a == receipt_c → " +
    (receipt_a.state_hash() == receipt_c.state_hash()).to_string(),
  )
}
