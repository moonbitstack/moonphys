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
/// A 3D rigid body: a sphere or axis-aligned box with position, velocity,
/// inverse mass, surface material and a `BodyKind`.
///
/// `inv_mass` is `1 / mass` for dynamic bodies and `0` for static bodies.
#derive(Eq, Debug)
pub(all) struct Body3D {
  mut x : Double
  mut y : Double
  mut z : Double
  mut vx : Double
  mut vy : Double
  mut vz : Double
  inv_mass : Double
  shape : @spec.Shape3D
  material : @spec.Material
  kind : @spec.BodyKind
}

///|
/// Create a dynamic body with finite `mass`. A non-positive mass is treated as
/// infinite (inverse mass `0`).
///
/// `material` defaults to `@spec.Material::default()`.
pub fn Body3D::dynamic(
  x : Double,
  y : Double,
  z : Double,
  mass : Double,
  shape : @spec.Shape3D,
  material~ : @spec.Material = @spec.Material::default(),
) -> Body3D {
  let inv_mass = if mass > 0.0 { 1.0 / mass } else { 0.0 }
  {
    x,
    y,
    z,
    vx: 0.0,
    vy: 0.0,
    vz: 0.0,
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
pub fn Body3D::static_body(
  x : Double,
  y : Double,
  z : Double,
  shape : @spec.Shape3D,
  material~ : @spec.Material = @spec.Material::default(),
) -> Body3D {
  {
    x,
    y,
    z,
    vx: 0.0,
    vy: 0.0,
    vz: 0.0,
    inv_mass: 0.0,
    shape,
    material,
    kind: @spec.BodyKind::Static,
  }
}

///|
fn body_aabb3(b : Body3D) -> @moonmath.Aabb3 {
  let (hx, hy, hz) = match b.shape {
    @spec.Shape3D::Sphere(r) => (r, r, r)
    @spec.Shape3D::Box3(w, h, d) => (w, h, d)
  }
  @moonmath.Aabb3::new(
    @moonmath.Vec3::new(
      Float::from_double(b.x - hx),
      Float::from_double(b.y - hy),
      Float::from_double(b.z - hz),
    ),
    @moonmath.Vec3::new(
      Float::from_double(b.x + hx),
      Float::from_double(b.y + hy),
      Float::from_double(b.z + hz),
    ),
  )
}

///|
/// A deterministic 3D physics world: gravity and ordered bodies.
///
/// Bodies are addressed by their index, which is returned by `add_body`.
#derive(Eq, Debug)
pub(all) struct World3D {
  gx : Double
  gy : Double
  gz : Double
  bodies : Array[Body3D]
}

///|
/// Create an empty world. Gravity defaults to earth gravity along `-y`
/// (`0.0`, `-9.80665`, `0.0`).
pub fn World3D::new(
  gx~ : Double = 0.0,
  gy~ : Double = -9.80665,
  gz~ : Double = 0.0,
) -> World3D {
  { gx, gy, gz, bodies: [], }
}

///|
/// Append `body` and return its index. Indices are stable until the world is
/// rebuilt.
pub fn World3D::add_body(self : World3D, b : Body3D) -> Int32 {
  let id = self.bodies.length()
  self.bodies.push(b)
  id
}

///|
fn collide_3d(i : Int32, j : Int32, a : Body3D, b : Body3D) -> @spec.Contact3D? {
  match (a.shape, b.shape) {
    (@spec.Shape3D::Sphere(ra), @spec.Shape3D::Sphere(rb)) => {
      let dx = b.x - a.x
      let dy = b.y - a.y
      let dz = b.z - a.z
      let d2 = dx * dx + dy * dy + dz * dz
      let rsum = ra + rb
      if d2 >= rsum * rsum {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          Some({
            a: i,
            b: j,
            nx: dx / d,
            ny: dy / d,
            nz: dz / d,
            penetration: rsum - d,
          })
        } else {
          Some({ a: i, b: j, nx: 0.0, ny: 1.0, nz: 0.0, penetration: rsum, })
        }
      }
    }
    (@spec.Shape3D::Sphere(r), @spec.Shape3D::Box3(hw, hh, hd)) => {
      let cx = clamp(a.x, b.x - hw, b.x + hw)
      let cy = clamp(a.y, b.y - hh, b.y + hh)
      let cz = clamp(a.z, b.z - hd, b.z + hd)
      let dx = cx - a.x
      let dy = cy - a.y
      let dz = cz - a.z
      let d2 = dx * dx + dy * dy + dz * dz
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          Some({
            a: i,
            b: j,
            nx: dx / d,
            ny: dy / d,
            nz: dz / d,
            penetration: r - d,
          })
        } else {
          Some({ a: i, b: j, nx: 0.0, ny: -1.0, nz: 0.0, penetration: r, })
        }
      }
    }
    _ => None
  }
}

///|
/// Advance the world by one fixed timestep `dt`.
///
/// The step applies gravity to dynamic bodies, queries the `Bvh3` broad phase,
/// resolves sphere and sphere-box pairs with impulse response and positional
/// correction, then integrates positions. Kinematic bodies move by velocity
/// without gravity; static bodies never move.
pub fn World3D::step(self : World3D, dt : Double) -> Unit {
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic => {
        b.vx += self.gx * dt
        b.vy += self.gy * dt
        b.vz += self.gz * dt
      }
      _ => ()
    }
  }
  let boxes : Array[@moonmath.Aabb3] = []
  for b in self.bodies {
    boxes.push(body_aabb3(b))
  }
  let bp = @spec.BvhBroadPhase3::new()
  let pairs = @spec.BroadPhase3::query_pairs(bp, boxes)
  for pair in pairs {
    let (i, j) = pair
    let a = self.bodies[i]
    let b = self.bodies[j]
    let inv_sum = a.inv_mass + b.inv_mass
    if inv_sum <= 0.0 {
      continue
    }
    match collide_3d(i, j, a, b) {
      None => ()
      Some(c) => {
        let rvx = b.vx - a.vx
        let rvy = b.vy - a.vy
        let rvz = b.vz - a.vz
        let vn = rvx * c.nx + rvy * c.ny + rvz * c.nz
        if vn < 0.0 {
          let e = if a.material.restitution > b.material.restitution {
            a.material.restitution
          } else {
            b.material.restitution
          }
          let j_imp = -(1.0 + e) * vn / inv_sum
          a.vx -= j_imp * a.inv_mass * c.nx
          a.vy -= j_imp * a.inv_mass * c.ny
          a.vz -= j_imp * a.inv_mass * c.nz
          b.vx += j_imp * b.inv_mass * c.nx
          b.vy += j_imp * b.inv_mass * c.ny
          b.vz += j_imp * b.inv_mass * c.nz
        }
        let corr = c.penetration * 0.8 / inv_sum
        a.x -= corr * a.inv_mass * c.nx
        a.y -= corr * a.inv_mass * c.ny
        a.z -= corr * a.inv_mass * c.nz
        b.x += corr * b.inv_mass * c.nx
        b.y += corr * b.inv_mass * c.ny
        b.z += corr * b.inv_mass * c.nz
      }
    }
  }
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic | @spec.BodyKind::Kinematic => {
        b.x += b.vx * dt
        b.y += b.vy * dt
        b.z += b.vz * dt
      }
      @spec.BodyKind::Static => ()
    }
  }
}

///|
/// Intersection test between a sphere at `(sx, sy, sz)` with radius `r` and an
/// axis-aligned box centred at `(bx, by, bz)` with half extents `(hw, hh, hd)`.
///
/// Returns `true` when the sphere overlaps or touches the box.
pub fn gjk_sphere_box(
  sx : Double,
  sy : Double,
  sz : Double,
  r : Double,
  bx : Double,
  by : Double,
  bz : Double,
  hw : Double,
  hh : Double,
  hd : Double,
) -> Bool {
  let cx = clamp(sx, bx - hw, bx + hw)
  let cy = clamp(sy, by - hh, by + hh)
  let cz = clamp(sz, bz - hd, bz + hd)
  let dx = sx - cx
  let dy = sy - cy
  let dz = sz - cz
  dx * dx + dy * dy + dz * dz <= r * r
}

///|
/// Cast a ray `(ox, oy, oz) + t * (dx, dy, dz)` against a sphere centred at
/// `(cx, cy, cz)` with radius `r`.
///
/// Returns the distance `t` to the nearest hit, `Some(0.0)` when the origin is
/// inside the sphere, and `None` when the ray misses.
pub fn raycast_sphere(
  ox : Double,
  oy : Double,
  oz : Double,
  dx : Double,
  dy : Double,
  dz : Double,
  cx : Double,
  cy : Double,
  cz : Double,
  r : Double,
) -> Double? {
  let mx = ox - cx
  let my = oy - cy
  let mz = oz - cz
  let a = dx * dx + dy * dy + dz * dz
  let b = mx * dx + my * dy + mz * dz
  let c = mx * mx + my * my + mz * mz - r * r
  if c > 0.0 && b > 0.0 {
    return None
  }
  let disc = b * b - a * c
  if disc < 0.0 {
    return None
  }
  let t = (-b - disc.sqrt()) / a
  Some(if t < 0.0 { 0.0 } else { t })
}
