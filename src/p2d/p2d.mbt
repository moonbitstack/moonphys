///|
fn clamp(v : Double, lo : Double, hi : Double) -> Double {
  if v < lo {
    lo
  } else if v > hi {
    hi
  } else {
    v
  }
}

///|
/// A 2D rigid body: a circle or axis-aligned box with position, velocity,
/// inverse mass, surface material and a `BodyKind`.
///
/// `inv_mass` is `1 / mass` for dynamic bodies and `0` for static bodies.
/// `shape` and `material` travel with the body so the solver stays stateless.
#derive(Eq, Debug)
pub(all) struct Body2D {
  mut x : Double
  mut y : Double
  mut vx : Double
  mut vy : Double
  inv_mass : Double
  shape : @spec.Shape2D
  material : @spec.Material
  kind : @spec.BodyKind
}

///|
/// Create a dynamic body with finite `mass`. A non-positive mass is treated as
/// infinite (the body is stored with inverse mass `0`).
///
/// `material` defaults to `@spec.Material::default()`.
pub fn Body2D::dynamic(
  x : Double,
  y : Double,
  mass : Double,
  shape : @spec.Shape2D,
  material~ : @spec.Material = @spec.Material::default(),
) -> Body2D {
  let inv_mass = if mass > 0.0 { 1.0 / mass } else { 0.0 }
  {
    x,
    y,
    vx: 0.0,
    vy: 0.0,
    inv_mass,
    shape,
    material,
    kind: @spec.BodyKind::Dynamic,
  }
}

///|
/// Create an immovable body with inverse mass `0`.
///
/// `material` defaults to `@spec.Material::default()` and still contributes
/// restitution when another body hits it.
pub fn Body2D::static_body(
  x : Double,
  y : Double,
  shape : @spec.Shape2D,
  material~ : @spec.Material = @spec.Material::default(),
) -> Body2D {
  {
    x,
    y,
    vx: 0.0,
    vy: 0.0,
    inv_mass: 0.0,
    shape,
    material,
    kind: @spec.BodyKind::Static,
  }
}

///|
fn body_aabb2(b : Body2D) -> @moonmath.Aabb2 {
  let (hx, hy) = match b.shape {
    @spec.Shape2D::Circle(r) => (r, r)
    @spec.Shape2D::Box2(w, h) => (w, h)
  }
  @moonmath.Aabb2::new(
    @moonmath.Vec2::new(
      Float::from_double(b.x - hx),
      Float::from_double(b.y - hy),
    ),
    @moonmath.Vec2::new(
      Float::from_double(b.x + hx),
      Float::from_double(b.y + hy),
    ),
  )
}

///|
/// A soft distance joint between bodies `a` and `b`.
///
/// Each step moves the pair toward `rest_len` proportionally to `stiffness`;
/// the correction is split by inverse mass so static anchors stay fixed.
#derive(Eq, Debug)
pub(all) struct DistanceJoint2D {
  a : Int32
  b : Int32
  rest_len : Double
  stiffness : Double
}

///|
/// A deterministic 2D physics world: gravity, ordered bodies and joints.
///
/// Bodies are addressed by their index, which is returned by `add_body`.
#derive(Eq, Debug)
pub(all) struct World2D {
  gx : Double
  gy : Double
  bodies : Array[Body2D]
  joints : Array[DistanceJoint2D]
}

///|
/// Create an empty world. Gravity defaults to earth gravity along `-y`
/// (`0.0`, `-9.80665`).
pub fn World2D::new(gx~ : Double = 0.0, gy~ : Double = -9.80665) -> World2D {
  { gx, gy, bodies: [], joints: [], }
}

///|
/// Append `body` and return its index. Indices are stable until the world is
/// rebuilt.
pub fn World2D::add_body(self : World2D, b : Body2D) -> Int32 {
  let id = self.bodies.length()
  self.bodies.push(b)
  id
}

///|
/// Add a distance joint between bodies `a` and `b` with rest length `rest_len`.
/// `stiffness` defaults to `1.0`, a full correction each substep.
pub fn World2D::add_distance_joint(
  self : World2D,
  a : Int32,
  b : Int32,
  rest_len : Double,
  stiffness~ : Double = 1.0,
) -> Unit {
  self.joints.push({ a, b, rest_len, stiffness, })
}

///|
fn collide_2d(i : Int32, j : Int32, a : Body2D, b : Body2D) -> @spec.Contact2D? {
  match (a.shape, b.shape) {
    (@spec.Shape2D::Circle(ra), @spec.Shape2D::Circle(rb)) => {
      let dx = b.x - a.x
      let dy = b.y - a.y
      let d2 = dx * dx + dy * dy
      let rsum = ra + rb
      if d2 >= rsum * rsum {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          Some({ a: i, b: j, nx: dx / d, ny: dy / d, penetration: rsum - d, })
        } else {
          Some({ a: i, b: j, nx: 0.0, ny: 1.0, penetration: rsum, })
        }
      }
    }
    (@spec.Shape2D::Circle(r), @spec.Shape2D::Box2(hw, hh)) => {
      let cx = clamp(a.x, b.x - hw, b.x + hw)
      let cy = clamp(a.y, b.y - hh, b.y + hh)
      let dx = cx - a.x
      let dy = cy - a.y
      let d2 = dx * dx + dy * dy
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          Some({ a: i, b: j, nx: dx / d, ny: dy / d, penetration: r - d, })
        } else {
          Some({ a: i, b: j, nx: 0.0, ny: -1.0, penetration: r, })
        }
      }
    }
    (@spec.Shape2D::Box2(hw, hh), @spec.Shape2D::Circle(r)) => {
      let cx = clamp(b.x, a.x - hw, a.x + hw)
      let cy = clamp(b.y, a.y - hh, a.y + hh)
      let dx = b.x - cx
      let dy = b.y - cy
      let d2 = dx * dx + dy * dy
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          Some({ a: i, b: j, nx: dx / d, ny: dy / d, penetration: r - d, })
        } else {
          Some({ a: i, b: j, nx: 0.0, ny: 1.0, penetration: r, })
        }
      }
    }
    (@spec.Shape2D::Box2(hwa, hha), @spec.Shape2D::Box2(hwb, hhb)) => {
      let dx = b.x - a.x
      let px = hwa + hwb - dx.abs()
      if px <= 0.0 {
        return None
      }
      let dy = b.y - a.y
      let py = hha + hhb - dy.abs()
      if py <= 0.0 {
        return None
      }
      if px < py {
        let nx = if dx < 0.0 { -1.0 } else { 1.0 }
        Some({ a: i, b: j, nx, ny: 0.0, penetration: px, })
      } else {
        let ny = if dy < 0.0 { -1.0 } else { 1.0 }
        Some({ a: i, b: j, nx: 0.0, ny, penetration: py, })
      }
    }
  }
}

///|
/// Advance the world by one fixed timestep `dt`.
///
/// The step applies gravity to dynamic bodies, queries the `Bvh2` broad phase,
/// resolves overlapping pairs with impulse response and positional correction,
/// relaxes distance joints, and finally integrates positions. Kinematic bodies
/// move by velocity without gravity; static bodies never move.
pub fn World2D::step(self : World2D, dt : Double) -> Unit {
  // 1. Semi-implicit Euler velocity integration
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic => {
        b.vx += self.gx * dt
        b.vy += self.gy * dt
      }
      _ => ()
    }
  }
  // 2. Broadphase via moonmath Bvh2
  let boxes : Array[@moonmath.Aabb2] = []
  for b in self.bodies {
    boxes.push(body_aabb2(b))
  }
  let bp = @spec.BvhBroadPhase2::new()
  let pairs = @spec.BroadPhase2::query_pairs(bp, boxes)
  for pair in pairs {
    let (i, j) = pair
    let a = self.bodies[i]
    let b = self.bodies[j]
    let inv_sum = a.inv_mass + b.inv_mass
    if inv_sum <= 0.0 {
      continue
    }
    match collide_2d(i, j, a, b) {
      None => ()
      Some(c) => {
        let rvx = b.vx - a.vx
        let rvy = b.vy - a.vy
        let vn = rvx * c.nx + rvy * c.ny
        if vn < 0.0 {
          let e = if a.material.restitution > b.material.restitution {
            a.material.restitution
          } else {
            b.material.restitution
          }
          let j_imp = -(1.0 + e) * vn / inv_sum
          a.vx -= j_imp * a.inv_mass * c.nx
          a.vy -= j_imp * a.inv_mass * c.ny
          b.vx += j_imp * b.inv_mass * c.nx
          b.vy += j_imp * b.inv_mass * c.ny
        }
        // Positional correction
        let corr = c.penetration * 0.8 / inv_sum
        a.x -= corr * a.inv_mass * c.nx
        a.y -= corr * a.inv_mass * c.ny
        b.x += corr * b.inv_mass * c.nx
        b.y += corr * b.inv_mass * c.ny
      }
    }
  }
  // 3. Distance joints
  for jnt in self.joints {
    let a = self.bodies[jnt.a]
    let b = self.bodies[jnt.b]
    let inv_sum = a.inv_mass + b.inv_mass
    if inv_sum <= 0.0 {
      continue
    }
    let dx = b.x - a.x
    let dy = b.y - a.y
    let dist = (dx * dx + dy * dy).sqrt()
    if dist > 1.0e-12 {
      let err = (dist - jnt.rest_len) * jnt.stiffness / inv_sum
      let nx = dx / dist
      let ny = dy / dist
      a.x += err * a.inv_mass * nx
      a.y += err * a.inv_mass * ny
      b.x -= err * b.inv_mass * nx
      b.y -= err * b.inv_mass * ny
    }
  }
  // 4. Integrate positions
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic | @spec.BodyKind::Kinematic => {
        b.x += b.vx * dt
        b.y += b.vy * dt
      }
      @spec.BodyKind::Static => ()
    }
  }
}

///|
/// Swept circle-circle continuous collision detection.
///
/// Returns the time of impact in `[0, 1]` as a fraction of `dt`, `Some(0.0)`
/// when the circles already overlap, and `None` when they never meet during
/// the step.
pub fn toi_circle_circle(
  x1 : Double,
  y1 : Double,
  vx1 : Double,
  vy1 : Double,
  r1 : Double,
  x2 : Double,
  y2 : Double,
  vx2 : Double,
  vy2 : Double,
  r2 : Double,
  dt : Double,
) -> Double? {
  let sx = x2 - x1
  let sy = y2 - y1
  let rsum = r1 + r2
  let c = sx * sx + sy * sy - rsum * rsum
  if c <= 0.0 {
    return Some(0.0)
  }
  let dvx = (vx2 - vx1) * dt
  let dvy = (vy2 - vy1) * dt
  let a = dvx * dvx + dvy * dvy
  if a <= 1.0e-14 {
    return None
  }
  let b = sx * dvx + sy * dvy
  if b >= 0.0 {
    return None
  }
  let disc = b * b - a * c
  if disc < 0.0 {
    return None
  }
  let t = (-b - disc.sqrt()) / a
  if t >= 0.0 && t <= 1.0 {
    Some(t)
  } else {
    None
  }
}

///|
/// Deterministic FNV-1a state hash across every body's position and velocity.
///
/// Two worlds that followed the same inputs produce the same `UInt64` on all
/// targets, which makes rollback and replay verification cheap.
pub fn World2D::state_hash(self : World2D) -> UInt64 {
  let mut h : UInt64 = 14695981039346656037UL
  let prime : UInt64 = 1099511628211UL
  for b in self.bodies {
    let vals = [b.x, b.y, b.vx, b.vy]
    for v in vals {
      let bits = v.reinterpret_as_uint64()
      h = (h ^ bits) * prime
    }
  }
  h
}
