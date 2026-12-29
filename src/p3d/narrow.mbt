///|
fn box_box_3d(
  i : Int32,
  j : Int32,
  a : Body3D,
  hwa : Double,
  hha : Double,
  hda : Double,
  b : Body3D,
  hwb : Double,
  hhb : Double,
  hdb : Double,
) -> @spec.Contact3D? {
  let aligned = a.qx.abs() < 1.0e-9 &&
    a.qy.abs() < 1.0e-9 &&
    a.qz.abs() < 1.0e-9 &&
    b.qx.abs() < 1.0e-9 &&
    b.qy.abs() < 1.0e-9 &&
    b.qz.abs() < 1.0e-9
  if aligned {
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
    let dz = b.z - a.z
    let pz = hda + hdb - dz.abs()
    if pz <= 0.0 {
      return None
    }
    if px <= py && px <= pz {
      Some({
        a: i,
        b: j,
        nx: if dx < 0.0 {
          -1.0
        } else {
          1.0
        },
        ny: 0.0,
        nz: 0.0,
        penetration: px,
      })
    } else if py <= pz {
      Some({
        a: i,
        b: j,
        nx: 0.0,
        ny: if dy < 0.0 {
          -1.0
        } else {
          1.0
        },
        nz: 0.0,
        penetration: py,
      })
    } else {
      Some({
        a: i,
        b: j,
        nx: 0.0,
        ny: 0.0,
        nz: if dz < 0.0 {
          -1.0
        } else {
          1.0
        },
        penetration: pz,
      })
    }
  } else {
    let axes = [
      qrot3(1.0, 0.0, 0.0, a.qx, a.qy, a.qz, a.qw),
      qrot3(0.0, 1.0, 0.0, a.qx, a.qy, a.qz, a.qw),
      qrot3(0.0, 0.0, 1.0, a.qx, a.qy, a.qz, a.qw),
      qrot3(1.0, 0.0, 0.0, b.qx, b.qy, b.qz, b.qw),
      qrot3(0.0, 1.0, 0.0, b.qx, b.qy, b.qz, b.qw),
      qrot3(0.0, 0.0, 1.0, b.qx, b.qy, b.qz, b.qw),
    ]
    let mut min_pen = 1.0e30
    let mut best = (0.0, 1.0, 0.0)
    let dx = b.x - a.x
    let dy = b.y - a.y
    let dz = b.z - a.z
    for ax in axes {
      let pa = support3_body(a, ax.0, ax.1, ax.2)
      let pb = support3_body(b, -ax.0, -ax.1, -ax.2)
      let pen = dot3(pa.0 - pb.0, pa.1 - pb.1, pa.2 - pb.2, ax.0, ax.1, ax.2)
      if pen <= 0.0 {
        return None
      }
      if pen < min_pen {
        min_pen = pen
        let sign = if dot3(dx, dy, dz, ax.0, ax.1, ax.2) < 0.0 {
          -1.0
        } else {
          1.0
        }
        best = (ax.0 * sign, ax.1 * sign, ax.2 * sign)
      }
    }
    Some({
      a: i,
      b: j,
      nx: best.0,
      ny: best.1,
      nz: best.2,
      penetration: min_pen,
    })
  }
}

///|
/// Narrow-phase 3D contact detection supporting Sphere, Box3 (incl. Box3-Box3
/// OBB/SAT), Capsule3, Segment3, and Hull3.
pub fn collide_3d(
  i : Int32,
  j : Int32,
  a : Body3D,
  b : Body3D,
) -> @spec.Contact3D? {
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
      let (lx, ly, lz) = qrot3(
        a.x - b.x,
        a.y - b.y,
        a.z - b.z,
        -b.qx,
        -b.qy,
        -b.qz,
        b.qw,
      )
      let cx = clamp(lx, -hw, hw)
      let cy = clamp(ly, -hh, hh)
      let cz = clamp(lz, -hd, hd)
      let dx = cx - lx
      let dy = cy - ly
      let dz = cz - lz
      let d2 = dx * dx + dy * dy + dz * dz
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          let (nx, ny, nz) = qrot3(
            dx / d,
            dy / d,
            dz / d,
            b.qx,
            b.qy,
            b.qz,
            b.qw,
          )
          Some({ a: i, b: j, nx, ny, nz, penetration: r - d, })
        } else {
          let (nx, ny, nz) = qrot3(0.0, -1.0, 0.0, b.qx, b.qy, b.qz, b.qw)
          Some({ a: i, b: j, nx, ny, nz, penetration: r, })
        }
      }
    }
    (@spec.Shape3D::Box3(hw, hh, hd), @spec.Shape3D::Sphere(r)) => {
      let (lx, ly, lz) = qrot3(
        b.x - a.x,
        b.y - a.y,
        b.z - a.z,
        -a.qx,
        -a.qy,
        -a.qz,
        a.qw,
      )
      let cx = clamp(lx, -hw, hw)
      let cy = clamp(ly, -hh, hh)
      let cz = clamp(lz, -hd, hd)
      let dx = lx - cx
      let dy = ly - cy
      let dz = lz - cz
      let d2 = dx * dx + dy * dy + dz * dz
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          let (nx, ny, nz) = qrot3(
            dx / d,
            dy / d,
            dz / d,
            a.qx,
            a.qy,
            a.qz,
            a.qw,
          )
          Some({ a: i, b: j, nx, ny, nz, penetration: r - d, })
        } else {
          let (nx, ny, nz) = qrot3(0.0, 1.0, 0.0, a.qx, a.qy, a.qz, a.qw)
          Some({ a: i, b: j, nx, ny, nz, penetration: r, })
        }
      }
    }
    (@spec.Shape3D::Box3(hwa, hha, hda), @spec.Shape3D::Box3(hwb, hhb, hdb)) =>
      box_box_3d(i, j, a, hwa, hha, hda, b, hwb, hhb, hdb)
    _ => epa3(i, j, a, b)
  }
}

///|
/// Intersection test between a sphere and an axis-aligned box.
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
/// Cast a ray against a sphere, returning distance `t` or `None`.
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
  if a <= 1.0e-14 {
    return None
  }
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
