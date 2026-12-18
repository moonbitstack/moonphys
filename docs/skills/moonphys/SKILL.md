---
name: moonphys
description: "Use when simulating deterministic 2D or 3D rigid-body physics in MoonBit with moonphys: worlds, bodies, contact response, BVH broad phase, distance joints, swept CCD, sphere-box and ray queries, and parallel integration."
---

# moonphys

## Install

```sh
moon add moonbitstack/moonphys
```

Packages: `moonbitstack/moonphys` (constructors), `moonbitstack/moonphys/spec`
(shapes, materials, contacts, broad-phase traits), `moonbitstack/moonphys/p2d`
(2D world and CCD), `moonbitstack/moonphys/p3d` (3D world and queries), and
`moonbitstack/moonphys/laws` (proof lemmas).

## First 2D world

```moonbit
test "moonphys skill first world" {
  let world = @moonphys.world2d(gx=0.0, gy=-9.80665)
  let floor = @p2d.Body2D::static_body(0.0, -0.5, @spec.Shape2D::Box2(6.0, 0.5))
  let ball = @p2d.Body2D::dynamic(0.0, 3.0, 1.0, @spec.Shape2D::Circle(0.5))
  let floor_id = world.add_body(floor)
  let ball_id = world.add_body(ball)
  for _i = 0; _i < 120; _i = _i + 1 {
    world.step(1.0 / 60.0)
  }
  assert_eq(floor_id, 0)
  assert_eq(ball_id, 1)
  assert_true(world.bodies[ball_id].y > -0.5)
  assert_eq(world.state_hash(), 6749732189430291683UL)
}
```

## Recipes

**Distance joint.** `stiffness` defaults to `1.0`; a static anchor stays fixed.

```moonbit
test "moonphys skill distance joint" {
  let world = @moonphys.world2d(gx=0.0, gy=0.0)
  let pin = world.add_body(@p2d.Body2D::static_body(0.0, 0.0, @spec.Shape2D::Circle(0.1)))
  let bob = world.add_body(@p2d.Body2D::dynamic(2.0, 0.0, 1.0, @spec.Shape2D::Circle(0.2)))
  world.add_distance_joint(pin, bob, 1.0, stiffness=0.5)
  world.step(1.0 / 60.0)
  assert_eq(world.bodies[bob].x, 1.5)
}
```

**Swept circle CCD.** Returns a fraction of `dt` in `[0, 1]`, `Some(0.0)` when
already overlapping, and `None` when the circles never meet.

```moonbit
test "moonphys skill swept ccd" {
  let hit = @p2d.toi_circle_circle(0.0, 0.0, 10.0, 0.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.5, 0.2)
  let miss = @p2d.toi_circle_circle(0.0, 0.0, -5.0, 0.0, 0.5, 3.0, 0.0, 5.0, 0.0, 0.5, 1.0)
  assert_eq(hit, Some(0.5))
  assert_eq(miss, None)
}
```

**Broad phase.** `query_pairs` returns each overlapping pair once with `i < j`.

```moonbit
test "moonphys skill broad phase pairs" {
  let a = @moonmath.Aabb2::new(@moonmath.Vec2::new(0.0, 0.0), @moonmath.Vec2::new(2.0, 2.0))
  let b = @moonmath.Aabb2::new(@moonmath.Vec2::new(1.0, 1.0), @moonmath.Vec2::new(3.0, 3.0))
  let far = @moonmath.Aabb2::new(@moonmath.Vec2::new(8.0, 8.0), @moonmath.Vec2::new(9.0, 9.0))
  let pairs = @spec.BroadPhase2::query_pairs(@spec.BvhBroadPhase2::new(), [a, b, far])
  assert_eq(pairs, [(0, 1)])
}
```

**3D queries.** `gjk_sphere_box` treats touching as overlap; `raycast_sphere`
returns `Some(0.0)` for an origin inside the sphere and `None` on a miss.

```moonbit
test "moonphys skill 3d queries" {
  assert_true(@p3d.gjk_sphere_box(2.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0))
  assert_false(@p3d.gjk_sphere_box(3.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0))
  assert_eq(@p3d.raycast_sphere(0.0, 0.0, -5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), Some(4.0))
}
```

**Deterministic parallel integration and energy.**

```moonbit
test "moonphys skill parallel integration" {
  let fleet = @moonphys.world2d(gx=0.5, gy=-9.8)
  let serial = @moonphys.world2d(gx=0.5, gy=-9.8)
  for i in 0..<16 {
    let shape = @spec.Shape2D::Circle(0.5)
    ignore(fleet.add_body(@p2d.Body2D::dynamic(i.to_double(), 0.0, (i % 4 + 1).to_double(), shape)))
    ignore(serial.add_body(@p2d.Body2D::dynamic(i.to_double(), 0.0, (i % 4 + 1).to_double(), shape)))
  }
  for body in serial.bodies {
    body.vx += 0.5 * 0.016
    body.vy += -9.8 * 0.016
    body.x += body.vx * 0.016
    body.y += body.vy * 0.016
  }
  fleet.integrate_parallel(0.016, schedule=@par.ParSchedule::WorkStealing, grain=4)
  assert_eq(fleet.state_hash(), serial.state_hash())
  assert_eq(fleet.kinetic_energy_det(workers=1), fleet.kinetic_energy_det(workers=8))
}
```

## Pitfalls

- Step with a fixed `dt`; determinism and the `state_hash` replay receipt assume
  it.
- `World3D::step` resolves sphere–sphere and sphere–box pairs in `(a, b)` body
  order: a sphere contacts a box only when the sphere was added before the box.
  Box–box pairs are not resolved by the solver. For direct overlap tests use
  `gjk_sphere_box`.
- A dynamic body with non-positive mass has inverse mass `0` and behaves like a
  static body; `Body2D::static_body` / `Body3D::static_body` set the same flag
  explicitly.
- Contact normals point from the first body of the pair (`a`) to the second
  (`b`). `toi_circle_circle` returns a fraction of `dt`, not a world-space time.
- `World2D::state_hash` covers bodies only; joints are not hashed.
