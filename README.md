# moonphys

Deterministic 2D and 3D collision detection and rigid-body physics engine in pure MoonBit, using `moonmath/spatial` BVH broadphase with zero GPU dependencies.

## Packages

- `spec` — `Shape2D`, `Shape3D`, `Material`, `Contact2D`/`Contact3D`, and `BroadPhase2`/`BroadPhase3` (`BvhBroadPhase2`/`3`).
- `p2d` — `World2D`, `Body2D`, `DistanceJoint2D`, swept-circle CCD `toi_circle_circle`, and `state_hash`.
- `p3d` — `World3D`, `Body3D`, `gjk_sphere_box`, and `raycast_sphere`.

## Quick Start

```moonbit
test "readme quick start" {
  let w = @moonphys.world2d(gx=0.0, gy=0.0)
  let b = @p2d.Body2D::dynamic(0.0, 0.0, 1.0, @spec.Shape2D::Circle(0.5))
  let id = w.add_body(b)
  w.step(1.0 / 60.0)
  assert_eq(id, 0)
}
```

## Conformance

- Rigid-body impulse, constraint solver, and deterministic fixed-step invariants proved in `src/laws` (`moon prove src/laws`) and checked via `scripts/verify_phys_ref.py`.
