///|
/// How a body is moved by the solver.
///
/// `Static` bodies never move and have infinite mass. `Dynamic` bodies are
/// integrated with gravity, impulse response and positional correction.
/// `Kinematic` bodies keep their velocity but are not pushed by gravity.
#derive(Eq, Debug)
pub(all) enum BodyKind {
  Static
  Dynamic
  Kinematic
}

///|
/// Surface response of a colliding pair.
///
/// The solver combines two bodies by taking the larger restitution and the
/// geometric mean of their friction coefficients.
#derive(Eq, Debug)
pub(all) struct Material {
  restitution : Double
  friction : Double
}

///|
/// The default surface: half-elastic restitution `0.5` and friction `0.3`.
pub fn Material::default() -> Material {
  { restitution: 0.5, friction: 0.3, }
}

///|
/// 32-bit collision layer bitmask filter.
///
/// Two bodies collide only when `(a.group & b.mask) != 0 && (b.group & a.mask) != 0`.
#derive(Eq, Debug)
pub(all) struct CollisionFilter {
  group : UInt32
  mask : UInt32
}

///|
/// Default collision filter matching every layer.
pub fn CollisionFilter::all() -> CollisionFilter {
  { group: 0xFFFFFFFFU, mask: 0xFFFFFFFFU, }
}

///|
/// Symmetric bitmask compatibility check between two filters.
pub fn CollisionFilter::allows(
  self : CollisionFilter,
  other : CollisionFilter,
) -> Bool {
  (self.group & other.mask) != 0U && (other.group & self.mask) != 0U
}

///|
/// Collision shape understood by the 2D narrow phase.
///
/// `Circle(r)` is a disc of radius `r`; `Box2(hw, hh)` is a box with half
/// extents `hw` and `hh`; `Capsule2(r, hh)` is a vertical capsule of radius
/// `r` and half segment length `hh`; `Segment2(x1, y1, x2, y2)` is a local
/// line segment; `Poly2(verts)` is a convex polygon in counter-clockwise order.
#derive(Eq, Debug)
pub(all) enum Shape2D {
  Circle(Double)
  Box2(Double, Double)
  Capsule2(Double, Double)
  Segment2(Double, Double, Double, Double)
  Poly2(Array[(Double, Double)])
}

///|
/// Collision shape understood by the 3D narrow phase.
///
/// `Sphere(r)` is a ball of radius `r`; `Box3(hw, hh, hd)` is a box with half
/// extents `hw`, `hh` and `hd`; `Capsule3(r, hh)` is a Y-axis capsule with
/// radius `r` and half segment length `hh`; `Segment3(ax, ay, az, bx, by, bz)`
/// is a local segment; `Hull3(verts)` is a convex point hull.
#derive(Eq, Debug)
pub(all) enum Shape3D {
  Sphere(Double)
  Box3(Double, Double, Double)
  Capsule3(Double, Double)
  Segment3(Double, Double, Double, Double, Double, Double)
  Hull3(Array[(Double, Double, Double)])
}

///|
/// Open support-mapping seam for custom 2D convex shapes.
pub(open) trait Support2 {
  fn support2(Self, Double, Double) -> (Double, Double)
  fn aabb2(Self, Double, Double, Double) -> @moonmath.Aabb2
}

///|
/// Open support-mapping seam for custom 3D convex shapes.
pub(open) trait Support3 {
  fn support3(Self, Double, Double, Double) -> (Double, Double, Double)
  fn aabb3(Self, Double, Double, Double, Double, Double, Double, Double) -> @moonmath.Aabb3
}

///|
/// Analytical 2D mass and rotational inertia properties.
#derive(Eq, Debug)
pub(all) struct MassProps2 {
  mass : Double
  inv_mass : Double
  inertia : Double
  inv_inertia : Double
}

///|
/// Compute analytical mass and scalar moment of inertia for a 2D shape.
pub fn mass_props2(shape : Shape2D, mass : Double) -> MassProps2 {
  if mass <= 0.0 {
    return { mass: 0.0, inv_mass: 0.0, inertia: 0.0, inv_inertia: 0.0, }
  }
  let inertia = match shape {
    Circle(r) => 0.5 * mass * r * r
    Box2(hw, hh) => mass * (hw * hw + hh * hh) / 3.0
    Capsule2(r, hh) => {
      let cyl = mass * (r * r / 2.0 + 4.0 * hh * hh / 3.0)
      if cyl > 1.0e-12 {
        cyl
      } else {
        0.5 * mass * r * r
      }
    }
    Segment2(x1, y1, x2, y2) => {
      let dx = x2 - x1
      let dy = y2 - y1
      mass * (dx * dx + dy * dy) / 12.0
    }
    Poly2(vs) => {
      let mut max_r2 = 0.0
      for v in vs {
        let r2 = v.0 * v.0 + v.1 * v.1
        if r2 > max_r2 {
          max_r2 = r2
        }
      }
      0.5 * mass * max_r2
    }
  }
  let inv_inertia = if inertia > 1.0e-12 { 1.0 / inertia } else { 0.0 }
  { mass, inv_mass: 1.0 / mass, inertia, inv_inertia, }
}

///|
/// Analytical 3D mass and diagonal principal inertia properties.
#derive(Eq, Debug)
pub(all) struct MassProps3 {
  mass : Double
  inv_mass : Double
  ix : Double
  iy : Double
  iz : Double
  inv_ix : Double
  inv_iy : Double
  inv_iz : Double
}

///|
/// Compute analytical mass and principal moments of inertia for a 3D shape.
pub fn mass_props3(shape : Shape3D, mass : Double) -> MassProps3 {
  if mass <= 0.0 {
    return {
      mass: 0.0,
      inv_mass: 0.0,
      ix: 0.0,
      iy: 0.0,
      iz: 0.0,
      inv_ix: 0.0,
      inv_iy: 0.0,
      inv_iz: 0.0,
    }
  }
  let (ix, iy, iz) = match shape {
    Sphere(r) => {
      let i = 0.4 * mass * r * r
      (i, i, i)
    }
    Box3(hw, hh, hd) => {
      let x = mass * (hh * hh + hd * hd) / 3.0
      let y = mass * (hw * hw + hd * hd) / 3.0
      let z = mass * (hw * hw + hh * hh) / 3.0
      (x, y, z)
    }
    Capsule3(r, hh) => {
      let iy = 0.5 * mass * r * r
      let ix = mass * (0.25 * r * r + hh * hh / 3.0)
      (ix, iy, ix)
    }
    Segment3(ax, ay, az, bx, by, bz) => {
      let dx = bx - ax
      let dy = by - ay
      let dz = bz - az
      let i = mass * (dx * dx + dy * dy + dz * dz) / 12.0
      (i, i, i)
    }
    Hull3(vs) => {
      let mut max_r2 = 0.0
      for v in vs {
        let r2 = v.0 * v.0 + v.1 * v.1 + v.2 * v.2
        if r2 > max_r2 {
          max_r2 = r2
        }
      }
      let i = 0.4 * mass * max_r2
      (i, i, i)
    }
  }
  let inv = (v : Double) => if v > 1.0e-12 { 1.0 / v } else { 0.0 }
  {
    mass,
    inv_mass: 1.0 / mass,
    ix,
    iy,
    iz,
    inv_ix: inv(ix),
    inv_iy: inv(iy),
    inv_iz: inv(iz),
  }
}
