<div align="center">

# moonphys

**Deterministic collision detection and rigid-body physics in pure MoonBit.**

2D and 3D worlds with a BVH broad phase, contact response, swept continuous
collision, distance joints, sphere–box and ray queries, and parallel integration
that returns the same bits on every backend.

[Home](https://moonbitstack.github.io/moonphys/) ·
[Guide](https://moonbitstack.github.io/moonphys/guide.html) ·
[API](https://moonbitstack.github.io/moonphys/api.html) ·
[mooncakes](https://mooncakes.io/docs/moonbitstack/moonphys)

</div>

## Install

```sh
moon add moonbitstack/moonphys
```

## Quick start

Create a 2D world, add a static floor and a dynamic ball, then step the world
for two seconds of fixed 1/60 s ticks. The ball falls, rebounds, and the state
hash seals the run.

```moonbit
let world = @moonphys.world2d(gx=0.0, gy=-9.80665)
let ground = @p2d.Body2D::static_body(0.0, -0.5, @spec.Shape2D::Box2(6.0, 0.5))
let ball = @p2d.Body2D::dynamic(0.0, 3.0, 1.0, @spec.Shape2D::Circle(0.5))
let ground_id = world.add_body(ground)
let ball_id = world.add_body(ball)
for _i = 0; _i < 120; _i = _i + 1 {
  world.step(1.0 / 60.0)
}
assert_eq(ground_id, 0)
assert_eq(ball_id, 1)
assert_true(world.bodies[ball_id].y > -0.5)
assert_eq(world.state_hash(), 6749732189430291683UL)
```

## Packages

| Import | What it provides |
|:--|:--|
| `moonbitstack/moonphys` | `world2d`, `world3d`, `new_material` |
| `moonbitstack/moonphys/spec` | `Shape2D`, `Shape3D`, `Material`, `BodyKind`, `Contact2D`, `Contact3D`, `BroadPhase2`, `BroadPhase3`, `BvhBroadPhase2`, `BvhBroadPhase3` |
| `moonbitstack/moonphys/p2d` | `World2D`, `Body2D`, `DistanceJoint2D`, `toi_circle_circle`, parallel helpers |
| `moonbitstack/moonphys/p3d` | `World3D`, `Body3D`, `gjk_sphere_box`, `raycast_sphere`, parallel helpers |
| `moonbitstack/moonphys/laws` | Proof lemmas for `moon prove` |

## Broad phase

`BvhBroadPhase2` and `BvhBroadPhase3` build a bounding volume hierarchy over an
array of AABBs and return every overlapping pair once, with `i < j` in input
order. Both are available through the open `BroadPhase2` and `BroadPhase3`
traits.

```moonbit
let boxes = [
  @moonmath.Aabb2::new(@moonmath.Vec2::new(0.0, 0.0), @moonmath.Vec2::new(2.0, 2.0)),
  @moonmath.Aabb2::new(@moonmath.Vec2::new(1.0, 1.0), @moonmath.Vec2::new(3.0, 3.0)),
  @moonmath.Aabb2::new(@moonmath.Vec2::new(8.0, 8.0), @moonmath.Vec2::new(9.0, 9.0)),
]
let broad = @spec.BvhBroadPhase2::new()
let pairs = @spec.BroadPhase2::query_pairs(broad, boxes)
assert_eq(pairs, [(0, 1)])
```

## Materials and contact

A material carries restitution and friction; the defaults are `0.5` and `0.3`.
A contact between two bodies uses the larger restitution. Rebuild the classic
equal-mass exchange with restitution `1.0`: the striker stops and the target
leaves at twice the speed.

```moonbit
let yard = @moonphys.world2d(gx=0.0, gy=0.0)
let elastic = @moonphys.new_material(restitution=1.0, friction=0.0)
let striker = @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Circle(0.5), material=elastic)
striker.vx = 2.0
let target = @p2d.Body2D::dynamic(0.95, 0.0, 1.0, @spec.Shape2D::Circle(0.5), material=elastic)
let striker_id = yard.add_body(striker)
let target_id = yard.add_body(target)
yard.step(1.0 / 60.0)
assert_eq(yard.bodies[striker_id].vx, 0.0)
assert_eq(yard.bodies[target_id].vx, 2.0)
```

## Distance joints

`World2D::add_distance_joint` pulls a pair toward its rest length by the given
stiffness. The correction splits by inverse mass, so a static anchor stays
fixed. The default stiffness is `1.0`.

```moonbit
let pendulum = @moonphys.world2d(gx=0.0, gy=0.0)
let pin = pendulum.add_body(@p2d.Body2D::static_body(0.0, 0.0, @spec.Shape2D::Circle(0.1)))
let bob = pendulum.add_body(@p2d.Body2D::dynamic(2.0, 0.0, 1.0, @spec.Shape2D::Circle(0.2)))
pendulum.add_distance_joint(pin, bob, 1.0, stiffness=0.5)
pendulum.step(1.0 / 60.0)
assert_eq(pendulum.bodies[bob].x, 1.5)
```

## Swept continuous collision

`toi_circle_circle` solves the swept circle–circle quadratic in a step of
duration `dt` and returns the earliest impact fraction in `[0, 1]`. Circles
already overlapping return `Some(0.0)`; circles that never meet return `None`.

```moonbit
let hit = @p2d.toi_circle_circle(0.0, 0.0, 10.0, 0.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.5, 0.2)
let miss = @p2d.toi_circle_circle(0.0, 0.0, -5.0, 0.0, 0.5, 3.0, 0.0, 5.0, 0.0, 0.5, 1.0)
assert_eq(hit, Some(0.5))
assert_eq(miss, None)
```

## Three dimensions

`World3D` steps spheres and boxes with the same fixed-step API. Two standalone
predicates cover the geometry: `gjk_sphere_box` tests a sphere against an
axis-aligned box (touching counts as overlap), and `raycast_sphere` returns the
nearest ray hit distance, `Some(0.0)` when the origin is inside the sphere, or
`None` on a miss.

```moonbit
let space = @moonphys.world3d(gx=0.0, gy=-9.80665, gz=0.0)
let body_a = @p3d.Body3D::dynamic(0.0, 0.0, 0.0, 1.0, @spec.Shape3D::Sphere(0.5))
let body_b = @p3d.Body3D::dynamic(0.95, 0.0, 0.0, 1.0, @spec.Shape3D::Sphere(0.5))
body_a.vx = 2.0
let body_a_id = space.add_body(body_a)
let body_b_id = space.add_body(body_b)
space.step(1.0 / 60.0)
assert_eq(space.bodies[body_a_id].vx, 0.5)
assert_eq(space.bodies[body_b_id].vx, 1.5)
assert_true(@p3d.gjk_sphere_box(2.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0))
assert_eq(@p3d.raycast_sphere(0.0, 0.0, -5.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0), Some(4.0))
```

## Parallel integration

`integrate_parallel` runs the same per-body integration through `par_for`, and
`kinetic_energy_det` reduces energy through `par_reduce_det`. Both accept
worker and schedule settings, and both are bit-identical to the serial result.

```moonbit
let fleet = @moonphys.world2d(gx=0.5, gy=-9.8)
for i in 0..<32 {
  ignore(fleet.add_body(@p2d.Body2D::dynamic(i.to_double(), 0.0, (i % 4 + 1).to_double(), @spec.Shape2D::Circle(0.5))))
}
let serial = @moonphys.world2d(gx=0.5, gy=-9.8)
for i in 0..<32 {
  ignore(serial.add_body(@p2d.Body2D::dynamic(i.to_double(), 0.0, (i % 4 + 1).to_double(), @spec.Shape2D::Circle(0.5))))
}
for body in serial.bodies {
  body.vx += 0.5 * 0.016
  body.vy += -9.8 * 0.016
  body.x += body.vx * 0.016
  body.y += body.vy * 0.016
}
fleet.integrate_parallel(0.016, schedule=@par.ParSchedule::WorkStealing, grain=4)
assert_eq(fleet.state_hash(), serial.state_hash())
let energy = fleet.kinetic_energy_det(workers=4)
assert_true(energy > 0.0)
```

## Behavior notes

- **Fixed step.** `World2D::step` and `World3D::step` are deterministic functions
  of the world state and `dt`. `World2D::state_hash` is a 64-bit FNV-1a digest
  over every body's position and velocity.
- **Body kinds.** Static bodies have inverse mass `0` and never move. Dynamic
  bodies take gravity, impulses and positional correction. Kinematic bodies
  keep their velocity and ignore gravity.
- **Mass.** A dynamic body with non-positive mass is stored with inverse mass
  `0`, like a static body.
- **3D narrow phase.** `World3D::step` resolves sphere–sphere and sphere–box
  pairs in body order `(a, b)`; a sphere contacts a box when the sphere is added
  before the box. Box–box pairs are not resolved by the solver. Use
  `gjk_sphere_box` or `raycast_sphere` for direct geometric queries.
- **Contact normals.** Normals always point from the first body of the pair to
  the second.

## Conformance

CI verifies all targets on `ubuntu-26.04`, `macos-26`, and `windows-2025`, and runs a parallel `conformance` job covering `moon prove src/laws` formal invariants, `scripts/verify_phys_ref.py`, `moon test` conformance suite.

## License

Apache-2.0. See [LICENSE](LICENSE).
