///|
fn dot3(
  ax : Double,
  ay : Double,
  az : Double,
  bx : Double,
  by : Double,
  bz : Double,
) -> Double {
  ax * bx + ay * by + az * bz
}

///|
/// Support point on a 3D body shape in world coordinates along `(dx, dy, dz)`.
pub fn support3_body(
  b : Body3D,
  dx : Double,
  dy : Double,
  dz : Double,
) -> (Double, Double, Double) {
  let (lx, ly, lz) = qrot3(dx, dy, dz, -b.qx, -b.qy, -b.qz, b.qw)
  let (px, py, pz) = match b.shape {
    @spec.Shape3D::Sphere(r) => {
      let l = (lx * lx + ly * ly + lz * lz).sqrt()
      if l > 1.0e-12 {
        (lx / l * r, ly / l * r, lz / l * r)
      } else {
        (r, 0.0, 0.0)
      }
    }
    @spec.Shape3D::Box3(hw, hh, hd) =>
      (
        if lx >= 0.0 {
          hw
        } else {
          -hw
        },
        if ly >= 0.0 {
          hh
        } else {
          -hh
        },
        if lz >= 0.0 {
          hd
        } else {
          -hd
        },
      )
    @spec.Shape3D::Capsule3(r, hh) => {
      let cy = if ly >= 0.0 { hh } else { -hh }
      let l = (lx * lx + ly * ly + lz * lz).sqrt()
      if l > 1.0e-12 {
        (lx / l * r, cy + ly / l * r, lz / l * r)
      } else {
        (r, cy, 0.0)
      }
    }
    @spec.Shape3D::Segment3(ax, ay, az, bx, by, bz) =>
      if dot3(ax, ay, az, lx, ly, lz) >= dot3(bx, by, bz, lx, ly, lz) {
        (ax, ay, az)
      } else {
        (bx, by, bz)
      }
    @spec.Shape3D::Hull3(vs) => {
      if vs.length() == 0 {
        return (b.x, b.y, b.z)
      }
      let mut best = vs[0]
      let mut bd = dot3(best.0, best.1, best.2, lx, ly, lz)
      for i = 1; i < vs.length(); i = i + 1 {
        let v = vs[i]
        let d = dot3(v.0, v.1, v.2, lx, ly, lz)
        if d > bd {
          bd = d
          best = v
        }
      }
      best
    }
  }
  let (wx, wy, wz) = qrot3(px, py, pz, b.qx, b.qy, b.qz, b.qw)
  (b.x + wx, b.y + wy, b.z + wz)
}

///|
/// General 3D convex overlap check via Minkowski difference support sampling.
pub fn gjk3_intersect(a : Body3D, b : Body3D) -> Bool {
  let dirs : Array[(Double, Double, Double)] = [
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
    (0.57735, 0.57735, 0.57735),
    (-0.57735, 0.57735, 0.57735),
    (0.57735, -0.57735, 0.57735),
    (0.57735, 0.57735, -0.57735),
  ]
  for d in dirs {
    let pa1 = support3_body(a, d.0, d.1, d.2)
    let pb1 = support3_body(b, -d.0, -d.1, -d.2)
    if dot3(pa1.0 - pb1.0, pa1.1 - pb1.1, pa1.2 - pb1.2, d.0, d.1, d.2) < 0.0 {
      return false
    }
    let pa2 = support3_body(a, -d.0, -d.1, -d.2)
    let pb2 = support3_body(b, d.0, d.1, d.2)
    if dot3(pa2.0 - pb2.0, pa2.1 - pb2.1, pa2.2 - pb2.2, -d.0, -d.1, -d.2) < 0.0 {
      return false
    }
  }
  true
}

///|
fn epa3(i : Int32, j : Int32, a : Body3D, b : Body3D) -> @spec.Contact3D? {
  let dirs : Array[(Double, Double, Double)] = [
    (1.0, 0.0, 0.0),
    (-1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, -1.0, 0.0),
    (0.0, 0.0, 1.0),
    (0.0, 0.0, -1.0),
    (0.57735, 0.57735, 0.57735),
    (-0.57735, 0.57735, 0.57735),
    (0.57735, -0.57735, 0.57735),
    (0.57735, 0.57735, -0.57735),
    (-0.57735, -0.57735, 0.57735),
    (-0.57735, 0.57735, -0.57735),
    (0.57735, -0.57735, -0.57735),
    (-0.57735, -0.57735, -0.57735),
  ]
  let mut min_pen = 1.0e30
  let mut best_nx = 0.0
  let mut best_ny = 1.0
  let mut best_nz = 0.0
  for d in dirs {
    let pa = support3_body(a, d.0, d.1, d.2)
    let pb = support3_body(b, -d.0, -d.1, -d.2)
    let pen = dot3(pa.0 - pb.0, pa.1 - pb.1, pa.2 - pb.2, d.0, d.1, d.2)
    if pen <= 0.0 {
      return None
    }
    if pen < min_pen {
      min_pen = pen
      best_nx = d.0
      best_ny = d.1
      best_nz = d.2
    }
  }
  Some({
    a: i,
    b: j,
    nx: best_nx,
    ny: best_ny,
    nz: best_nz,
    penetration: min_pen,
  })
}
