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
fn shape_min_extent2(s : @spec.Shape2D) -> Double {
  match s {
    @spec.Shape2D::Circle(r) => r
    @spec.Shape2D::Box2(hw, hh) => if hw < hh { hw } else { hh }
    @spec.Shape2D::Capsule2(r, _) => r
    _ => 0.05
  }
}

///|
/// Bilateral conservative-advancement / binary-search TOI cast between two
/// translating (and optionally rotating) 2D rigid bodies over timestep `dt`.
pub fn toi_cast2(a : Body2D, b : Body2D, dt : Double) -> Double? {
  let pa = Body2D::{ ..a, }
  let pb = Body2D::{ ..b, }
  if collide_2d(0, 1, pa, pb) is Some(_) {
    return Some(0.0)
  }
  let dvx = (a.vx - b.vx) * dt
  let dvy = (a.vy - b.vy) * dt
  let disp = (dvx * dvx + dvy * dvy).sqrt()
  let ea = shape_min_extent2(a.shape)
  let eb = shape_min_extent2(b.shape)
  let min_e = if ea < eb { ea } else { eb }
  let step_e = if min_e > 1.0e-4 { min_e * 0.5 } else { 0.01 }
  let needed = (disp / step_e).ceil().to_int()
  let samples = if needed < 16 {
    16
  } else if needed > 1024 {
    1024
  } else {
    needed
  }
  let mut t_prev = 0.0
  for k = 1; k <= samples; k = k + 1 {
    let t = k.to_double() / samples.to_double()
    pa.x = a.x + a.vx * dt * t
    pa.y = a.y + a.vy * dt * t
    pa.rot = a.rot + a.omega * dt * t
    pb.x = b.x + b.vx * dt * t
    pb.y = b.y + b.vy * dt * t
    pb.rot = b.rot + b.omega * dt * t
    if collide_2d(0, 1, pa, pb) is Some(_) {
      let mut lo = t_prev
      let mut hi = t
      for _b = 0; _b < 16; _b = _b + 1 {
        let mid = 0.5 * (lo + hi)
        pa.x = a.x + a.vx * dt * mid
        pa.y = a.y + a.vy * dt * mid
        pa.rot = a.rot + a.omega * dt * mid
        pb.x = b.x + b.vx * dt * mid
        pb.y = b.y + b.vy * dt * mid
        pb.rot = b.rot + b.omega * dt * mid
        if collide_2d(0, 1, pa, pb) is Some(_) {
          hi = mid
        } else {
          lo = mid
        }
      }
      return Some(hi)
    }
    t_prev = t
  }
  None
}
