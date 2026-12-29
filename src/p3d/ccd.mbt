///|
/// Swept sphere-sphere continuous collision detection returning TOI in `[0, 1]`.
pub fn toi_sphere_sphere(
  x1 : Double,
  y1 : Double,
  z1 : Double,
  vx1 : Double,
  vy1 : Double,
  vz1 : Double,
  r1 : Double,
  x2 : Double,
  y2 : Double,
  z2 : Double,
  vx2 : Double,
  vy2 : Double,
  vz2 : Double,
  r2 : Double,
  dt : Double,
) -> Double? {
  let sx = x2 - x1
  let sy = y2 - y1
  let sz = z2 - z1
  let rsum = r1 + r2
  let c = sx * sx + sy * sy + sz * sz - rsum * rsum
  if c <= 0.0 {
    return Some(0.0)
  }
  let dvx = (vx2 - vx1) * dt
  let dvy = (vy2 - vy1) * dt
  let dvz = (vz2 - vz1) * dt
  let a = dvx * dvx + dvy * dvy + dvz * dvz
  if a <= 1.0e-14 {
    return None
  }
  let b = sx * dvx + sy * dvy + sz * dvz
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
fn shape_min_extent3(s : @spec.Shape3D) -> Double {
  match s {
    @spec.Shape3D::Sphere(r) => r
    @spec.Shape3D::Box3(hw, hh, hd) => {
      let m = if hw < hh { hw } else { hh }
      if m < hd {
        m
      } else {
        hd
      }
    }
    @spec.Shape3D::Capsule3(r, _) => r
    _ => 0.05
  }
}

///|
/// Bilateral conservative-advancement / binary-search TOI cast between two
/// moving 3D rigid bodies over timestep `dt`.
pub fn toi_cast3(a : Body3D, b : Body3D, dt : Double) -> Double? {
  let pa = Body3D::{ ..a, }
  let pb = Body3D::{ ..b, }
  if collide_3d(0, 1, pa, pb) is Some(_) {
    return Some(0.0)
  }
  let dvx = (a.vx - b.vx) * dt
  let dvy = (a.vy - b.vy) * dt
  let dvz = (a.vz - b.vz) * dt
  let disp = (dvx * dvx + dvy * dvy + dvz * dvz).sqrt()
  let ea = shape_min_extent3(a.shape)
  let eb = shape_min_extent3(b.shape)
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
    pa.z = a.z + a.vz * dt * t
    pb.x = b.x + b.vx * dt * t
    pb.y = b.y + b.vy * dt * t
    pb.z = b.z + b.vz * dt * t
    if collide_3d(0, 1, pa, pb) is Some(_) {
      let mut lo = t_prev
      let mut hi = t
      for _b = 0; _b < 16; _b = _b + 1 {
        let mid = 0.5 * (lo + hi)
        pa.x = a.x + a.vx * dt * mid
        pa.y = a.y + a.vy * dt * mid
        pa.z = a.z + a.vz * dt * mid
        pb.x = b.x + b.vx * dt * mid
        pb.y = b.y + b.vy * dt * mid
        pb.z = b.z + b.vz * dt * mid
        if collide_3d(0, 1, pa, pb) is Some(_) {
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
