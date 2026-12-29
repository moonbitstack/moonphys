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
/// A 2D rigid body with position, rotation, linear/angular velocity,
/// inverse mass/inertia, damping, collision filter, sleep state, and shape.
#derive(Eq, Debug)
pub(all) struct Body2D {
  mut x : Double
  mut y : Double
  mut vx : Double
  mut vy : Double
  mut rot : Double
  mut omega : Double
  inv_mass : Double
  mut inv_inertia : Double
  mut lin_damping : Double
  mut ang_damping : Double
  mut gravity_scale : Double
  mut filter : @spec.CollisionFilter
  mut is_sensor : Bool
  mut sleeping : Bool
  mut sleep_time : Double
  shape : @spec.Shape2D
  material : @spec.Material
  kind : @spec.BodyKind
}

///|
/// Create a dynamic body with finite `mass`. A non-positive mass is treated as
/// infinite (stored with inverse mass `0`).
pub fn Body2D::dynamic(
  x : Double,
  y : Double,
  mass : Double,
  shape : @spec.Shape2D,
  material~ : @spec.Material = @spec.Material::default(),
) -> Body2D {
  let props = @spec.mass_props2(shape, mass)
  {
    x,
    y,
    vx: 0.0,
    vy: 0.0,
    rot: 0.0,
    omega: 0.0,
    inv_mass: props.inv_mass,
    inv_inertia: props.inv_inertia,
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
/// Create an immovable static body with zero inverse mass and inertia.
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
    rot: 0.0,
    omega: 0.0,
    inv_mass: 0.0,
    inv_inertia: 0.0,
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
/// Create a kinematic body moved by velocity without gravity or impulse push.
pub fn Body2D::kinematic(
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
    rot: 0.0,
    omega: 0.0,
    inv_mass: 0.0,
    inv_inertia: 0.0,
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
/// Wake a sleeping body and reset its sleep timer.
pub fn Body2D::wake(self : Body2D) -> Unit {
  self.sleeping = false
  self.sleep_time = 0.0
}

///|
/// Apply a linear impulse `(jx, jy)` at world offset `(rx, ry)` from center.
pub fn Body2D::apply_impulse(
  self : Body2D,
  jx : Double,
  jy : Double,
  rx~ : Double = 0.0,
  ry~ : Double = 0.0,
) -> Unit {
  if self.inv_mass <= 0.0 {
    return
  }
  self.wake()
  self.vx += jx * self.inv_mass
  self.vy += jy * self.inv_mass
  self.omega += (rx * jy - ry * jx) * self.inv_inertia
}

///|
fn body_aabb2(b : Body2D) -> @moonmath.Aabb2 {
  let c = @math.cos(b.rot).abs()
  let s = @math.sin(b.rot).abs()
  let (hx, hy) = match b.shape {
    @spec.Shape2D::Circle(r) => (r, r)
    @spec.Shape2D::Box2(w, h) => (c * w + s * h, s * w + c * h)
    @spec.Shape2D::Capsule2(r, hh) => (r + s * hh, r + c * hh)
    @spec.Shape2D::Segment2(x1, y1, x2, y2) => {
      let cc = @math.cos(b.rot)
      let ss = @math.sin(b.rot)
      let ax = x1 * cc - y1 * ss
      let ay = x1 * ss + y1 * cc
      let bx = x2 * cc - y2 * ss
      let by = x2 * ss + y2 * cc
      let mx = if ax.abs() > bx.abs() { ax.abs() } else { bx.abs() }
      let my = if ay.abs() > by.abs() { ay.abs() } else { by.abs() }
      (mx, my)
    }
    @spec.Shape2D::Poly2(vs) => {
      let cc = @math.cos(b.rot)
      let ss = @math.sin(b.rot)
      let mut mx = 0.0
      let mut my = 0.0
      for v in vs {
        let rx = (v.0 * cc - v.1 * ss).abs()
        let ry = (v.0 * ss + v.1 * cc).abs()
        if rx > mx {
          mx = rx
        }
        if ry > my {
          my = ry
        }
      }
      (mx, my)
    }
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
