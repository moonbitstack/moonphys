---
name: moonphys
description: Use when simulating deterministic 2D or 3D rigid-body physics, BVH broadphase, CCD, joints, or GJK/raycast queries in MoonBit with moonphys.
---

# moonphys

## Core Workflow

1. Create a `@moonphys.world2d(...)` or `@moonphys.world3d(...)`.
2. Add `@p2d.Body2D::dynamic` / `static_body` or `@p3d.Body3D::dynamic` / `static_body`.
3. Step deterministically with `.step(dt)` and hash state with `.state_hash()` for rollback verification.
