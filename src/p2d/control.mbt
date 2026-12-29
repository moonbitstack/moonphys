///|
/// Cast a 2D ray `(ox, oy) + t * (dx, dy)` against a circle.
pub fn raycast_circle2(
  ox : Double,
  oy : Double,
  dx : Double,
  dy : Double,
  cx : Double,
  cy : Double,
  r : Double,
) -> Double? {
  let mx = ox - cx
  let my = oy - cy
  let a = dx * dx + dy * dy
  if a <= 1.0e-14 {
    return None
  }
  let b = mx * dx + my * dy
  let c = mx * mx + my * my - r * r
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

///|
/// Cast a 2D ray against an axis-aligned box `(cx-hw, cy-hh)..(cx+hw, cy+hh)`.
pub fn raycast_box2(
  ox : Double,
  oy : Double,
  dx : Double,
  dy : Double,
  cx : Double,
  cy : Double,
  hw : Double,
  hh : Double,
) -> (Double, Double, Double)? {
  let mut tmin = 0.0
  let mut tmax = 1.0e30
  let mut nx = 0.0
  let mut ny = 0.0
  if dx.abs() < 1.0e-12 {
    if ox < cx - hw || ox > cx + hw {
      return None
    }
  } else {
    let inv = 1.0 / dx
    let mut t1 = (cx - hw - ox) * inv
    let mut t2 = (cx + hw - ox) * inv
    let mut s = -1.0
    if t1 > t2 {
      let tmp = t1
      t1 = t2
      t2 = tmp
      s = 1.0
    }
    if t1 > tmin {
      tmin = t1
      nx = s
      ny = 0.0
    }
    if t2 < tmax {
      tmax = t2
    }
    if tmin > tmax {
      return None
    }
  }
  if dy.abs() < 1.0e-12 {
    if oy < cy - hh || oy > cy + hh {
      return None
    }
  } else {
    let inv = 1.0 / dy
    let mut t1 = (cy - hh - oy) * inv
    let mut t2 = (cy + hh - oy) * inv
    let mut s = -1.0
    if t1 > t2 {
      let tmp = t1
      t1 = t2
      t2 = tmp
      s = 1.0
    }
    if t1 > tmin {
      tmin = t1
      nx = 0.0
      ny = s
    }
    if t2 < tmax {
      tmax = t2
    }
    if tmin > tmax {
      return None
    }
  }
  Some((tmin, nx, ny))
}

///|
/// Cast a 2D ray against the world, returning the nearest hit within `max_t`.
pub fn World2D::raycast(
  self : World2D,
  ox : Double,
  oy : Double,
  dx : Double,
  dy : Double,
  max_t~ : Double = 1.0e6,
  filter~ : @spec.QueryFilter = @spec.QueryFilter::all(),
) -> @spec.RayHit2? {
  let mut best : @spec.RayHit2? = None
  let mut best_t = max_t
  for i = 0; i < self.bodies.length(); i = i + 1 {
    if i == filter.exclude {
      continue
    }
    let b = self.bodies[i]
    if filter.ignore_sensors && b.is_sensor {
      continue
    }
    if (b.filter.group & filter.mask) == 0U {
      continue
    }
    match b.shape {
      @spec.Shape2D::Circle(r) =>
        match raycast_circle2(ox, oy, dx, dy, b.x, b.y, r) {
          Some(t) if t <= best_t => {
            best_t = t
            let hx = ox + dx * t
            let hy = oy + dy * t
            let l = ((hx - b.x) * (hx - b.x) + (hy - b.y) * (hy - b.y)).sqrt()
            let (nx, ny) = if l > 1.0e-12 {
              ((hx - b.x) / l, (hy - b.y) / l)
            } else {
              (0.0, 1.0)
            }
            best = Some({ body: i, t, x: hx, y: hy, nx, ny, })
          }
          _ => ()
        }
      @spec.Shape2D::Box2(hw, hh) => {
        let (lox, loy) = rot2(ox - b.x, oy - b.y, -b.rot)
        let (ldx, ldy) = rot2(dx, dy, -b.rot)
        match raycast_box2(lox, loy, ldx, ldy, 0.0, 0.0, hw, hh) {
          Some((t, lnx, lny)) if t <= best_t => {
            best_t = t
            let (nx, ny) = rot2(lnx, lny, b.rot)
            best = Some({ body: i, t, x: ox + dx * t, y: oy + dy * t, nx, ny, })
          }
          _ => ()
        }
      }
      _ => {
        let box = body_aabb2(b)
        let cx = 0.5 * (box.min.x.to_double() + box.max.x.to_double())
        let cy = 0.5 * (box.min.y.to_double() + box.max.y.to_double())
        let hw = 0.5 * (box.max.x.to_double() - box.min.x.to_double())
        let hh = 0.5 * (box.max.y.to_double() - box.min.y.to_double())
        match raycast_box2(ox, oy, dx, dy, cx, cy, hw, hh) {
          Some((t, nx, ny)) if t <= best_t => {
            best_t = t
            best = Some({ body: i, t, x: ox + dx * t, y: oy + dy * t, nx, ny, })
          }
          _ => ()
        }
      }
    }
  }
  best
}

///|
/// Return all body indices whose AABBs overlap `area`.
pub fn World2D::overlap_aabb(
  self : World2D,
  area : @moonmath.Aabb2,
  filter~ : @spec.QueryFilter = @spec.QueryFilter::all(),
) -> Array[Int32] {
  let out : Array[Int32] = []
  for i = 0; i < self.bodies.length(); i = i + 1 {
    if i == filter.exclude {
      continue
    }
    let b = self.bodies[i]
    if filter.ignore_sensors && b.is_sensor {
      continue
    }
    if (b.filter.group & filter.mask) == 0U {
      continue
    }
    let box = body_aabb2(b)
    if box.min.x <= area.max.x &&
      box.max.x >= area.min.x &&
      box.min.y <= area.max.y &&
      box.max.y >= area.min.y {
      out.push(i)
    }
  }
  out
}

///|
/// Kinematic 2D character controller supporting slope climbing and move-and-slide.
#derive(Eq, Debug)
pub(all) struct Character2D {
  body : Int32
  max_slope_cos : Double
  snap_dist : Double
  mut grounded : Bool
}

///|
/// Create a 2D kinematic character controller bound to body index `body`.
pub fn Character2D::new(
  body : Int32,
  max_slope_deg~ : Double = 45.0,
  snap_dist~ : Double = 0.2,
) -> Character2D {
  let rad = max_slope_deg * 3.141592653589793 / 180.0
  { body, max_slope_cos: @math.cos(rad), snap_dist, grounded: false, }
}

///|
/// Advance the character by desired displacement `(dx, dy)` using move-and-slide.
pub fn Character2D::move_and_slide(
  self : Character2D,
  world : World2D,
  dx : Double,
  dy : Double,
) -> Unit {
  if self.body < 0 || self.body >= world.bodies.length() {
    return
  }
  let me = world.bodies[self.body]
  me.x += dx
  me.y += dy
  self.grounded = false
  for i = 0; i < world.bodies.length(); i = i + 1 {
    if i == self.body {
      continue
    }
    let other = world.bodies[i]
    if other.is_sensor || !me.filter.allows(other.filter) {
      continue
    }
    match collide_2d(self.body, i, me, other) {
      Some(c) => {
        me.x -= c.nx * c.penetration
        me.y -= c.ny * c.penetration
        // Normal points from me to other; ground normal points up so -ny >= max_slope_cos
        if -c.ny >= self.max_slope_cos {
          self.grounded = true
        }
      }
      None => ()
    }
  }
}
