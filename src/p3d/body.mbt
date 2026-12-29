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
/// A 3D rigid body with position, quaternion orientation, linear/angular
/// velocity, inverse mass/diagonal inertia, damping, collision filter, sleep
/// state, and shape.
#derive(Eq, Debug)
pub(all) struct Body3D {
  mut x : Double
  mut y : Double
  mut z : Double
  mut vx : Double
  mut vy : Double
  mut vz : Double
  mut qx : Double
  mut qy : Double
  mut qz : Double
  mut qw : Double
  mut wx : Double
  mut wy : Double
  mut wz : Double
  inv_mass : Double
  mut inv_ix : Double
  mut inv_iy : Double
  mut inv_iz : Double
  mut lin_damping : Double
  mut ang_damping : Double
  mut gravity_scale : Double
  mut filter : @spec.CollisionFilter
  mut is_sensor : Bool
  mut sleeping : Bool
  mut sleep_time : Double
  shape : @spec.Shape3D
  material : @spec.Material
  kind : @spec.BodyKind
}

///|
/// Create a dynamic 3D body with finite `mass`. Non-positive mass is treated as
/// infinite (inverse mass `0`).
pub fn Body3D::dynamic(
  x : Double,
  y : Double,
  z : Double,
  mass : Double,
  shape : @spec.Shape3D,
  material~ : @spec.Material = @spec.Material::default(),
) -> Body3D {
  let p = @spec.mass_props3(shape, mass)
  {
    x,
    y,
    z,
    vx: 0.0,
    vy: 0.0,
    vz: 0.0,
    qx: 0.0,
    qy: 0.0,
    qz: 0.0,
    qw: 1.0,
    wx: 0.0,
    wy: 0.0,
    wz: 0.0,
    inv_mass: p.inv_mass,
    inv_ix: p.inv_ix,
    inv_iy: p.inv_iy,
    inv_iz: p.inv_iz,
    lin_damping: 0.0,
    ang_damping: 0.0,
    gravity_scale: 1.0,
    filter: @spec.CollisionFilter::all(),
    is_sensor: false,
    sleeping: false,
    sleep_time: 0.0,
    shape,
    material,
    kind: @spec.BodyKind::Dynamic,
  }
}

///|
/// Create an immovable static 3D body.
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
    qx: 0.0,
    qy: 0.0,
    qz: 0.0,
    qw: 1.0,
    wx: 0.0,
    wy: 0.0,
    wz: 0.0,
    inv_mass: 0.0,
    inv_ix: 0.0,
    inv_iy: 0.0,
    inv_iz: 0.0,
    lin_damping: 0.0,
    ang_damping: 0.0,
    gravity_scale: 0.0,
    filter: @spec.CollisionFilter::all(),
    is_sensor: false,
    sleeping: false,
    sleep_time: 0.0,
    shape,
    material,
    kind: @spec.BodyKind::Static,
  }
}

///|
/// Create a kinematic 3D body moved by velocity without gravity.
pub fn Body3D::kinematic(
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
    qx: 0.0,
    qy: 0.0,
    qz: 0.0,
    qw: 1.0,
    wx: 0.0,
    wy: 0.0,
    wz: 0.0,
    inv_mass: 0.0,
    inv_ix: 0.0,
    inv_iy: 0.0,
    inv_iz: 0.0,
    lin_damping: 0.0,
    ang_damping: 0.0,
    gravity_scale: 0.0,
    filter: @spec.CollisionFilter::all(),
    is_sensor: false,
    sleeping: false,
    sleep_time: 0.0,
    shape,
    material,
    kind: @spec.BodyKind::Kinematic,
  }
}

///|
/// Wake a sleeping 3D body and reset its sleep timer.
pub fn Body3D::wake(self : Body3D) -> Unit {
  self.sleeping = false
  self.sleep_time = 0.0
}

///|
/// Integrate quaternion orientation `(qx, qy, qz, qw)` by angular velocity `(wx, wy, wz)`.
fn integrate_quat(b : Body3D, dt : Double) -> Unit {
  let half = 0.5 * dt
  let dqx = (b.wx * b.qw + b.wy * b.qz - b.wz * b.qy) * half
  let dqy = (b.wy * b.qw + b.wz * b.qx - b.wx * b.qz) * half
  let dqz = (b.wz * b.qw + b.wx * b.qy - b.wy * b.qx) * half
  let dqw = (-b.wx * b.qx - b.wy * b.qy - b.wz * b.qz) * half
  b.qx += dqx
  b.qy += dqy
  b.qz += dqz
  b.qw += dqw
  let l = (b.qx * b.qx + b.qy * b.qy + b.qz * b.qz + b.qw * b.qw).sqrt()
  if l > 1.0e-12 {
    b.qx /= l
    b.qy /= l
    b.qz /= l
    b.qw /= l
  }
}

///|
fn qrot3(
  vx : Double,
  vy : Double,
  vz : Double,
  qx : Double,
  qy : Double,
  qz : Double,
  qw : Double,
) -> (Double, Double, Double) {
  let tx = 2.0 * (qy * vz - qz * vy)
  let ty = 2.0 * (qz * vx - qx * vz)
  let tz = 2.0 * (qx * vy - qy * vx)
  (
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  )
}

///|
fn body_aabb3(b : Body3D) -> @moonmath.Aabb3 {
  let (hx, hy, hz) = match b.shape {
    @spec.Shape3D::Sphere(r) => (r, r, r)
    @spec.Shape3D::Box3(w, h, d) =>
      if b.qx.abs() < 1.0e-9 && b.qy.abs() < 1.0e-9 && b.qz.abs() < 1.0e-9 {
        (w, h, d)
      } else {
        let ax = qrot3(1.0, 0.0, 0.0, b.qx, b.qy, b.qz, b.qw)
        let ay = qrot3(0.0, 1.0, 0.0, b.qx, b.qy, b.qz, b.qw)
        let az = qrot3(0.0, 0.0, 1.0, b.qx, b.qy, b.qz, b.qw)
        (
          ax.0.abs() * w + ay.0.abs() * h + az.0.abs() * d,
          ax.1.abs() * w + ay.1.abs() * h + az.1.abs() * d,
          ax.2.abs() * w + ay.2.abs() * h + az.2.abs() * d,
        )
      }
    @spec.Shape3D::Capsule3(r, hh) => {
      let up = qrot3(0.0, hh, 0.0, b.qx, b.qy, b.qz, b.qw)
      (r + up.0.abs(), r + up.1.abs(), r + up.2.abs())
    }
    @spec.Shape3D::Segment3(ax, ay, az, bx, by, bz) => {
      let p1 = qrot3(ax, ay, az, b.qx, b.qy, b.qz, b.qw)
      let p2 = qrot3(bx, by, bz, b.qx, b.qy, b.qz, b.qw)
      let mx = if p1.0.abs() > p2.0.abs() { p1.0.abs() } else { p2.0.abs() }
      let my = if p1.1.abs() > p2.1.abs() { p1.1.abs() } else { p2.1.abs() }
      let mz = if p1.2.abs() > p2.2.abs() { p1.2.abs() } else { p2.2.abs() }
      (mx, my, mz)
    }
    @spec.Shape3D::Hull3(vs) => {
      let mut mx = 0.0
      let mut my = 0.0
      let mut mz = 0.0
      for v in vs {
        let p = qrot3(v.0, v.1, v.2, b.qx, b.qy, b.qz, b.qw)
        if p.0.abs() > mx {
          mx = p.0.abs()
        }
        if p.1.abs() > my {
          my = p.1.abs()
        }
        if p.2.abs() > mz {
          mz = p.2.abs()
        }
      }
      (mx, my, mz)
    }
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
