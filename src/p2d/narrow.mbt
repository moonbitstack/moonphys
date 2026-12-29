///|
fn dot2(ax : Double, ay : Double, bx : Double, by : Double) -> Double {
  ax * bx + ay * by
}

///|
fn cross2(ax : Double, ay : Double, bx : Double, by : Double) -> Double {
  ax * by - ay * bx
}

///|
fn rot2(x : Double, y : Double, ang : Double) -> (Double, Double) {
  let c = @math.cos(ang)
  let s = @math.sin(ang)
  (x * c - y * s, x * s + y * c)
}

///|
/// Support point on a 2D body shape in world coordinates along direction `(dx, dy)`.
pub fn support2_body(b : Body2D, dx : Double, dy : Double) -> (Double, Double) {
  let (lx, ly) = rot2(dx, dy, -b.rot)
  let (px, py) = match b.shape {
    @spec.Shape2D::Circle(r) => {
      let l = (lx * lx + ly * ly).sqrt()
      if l > 1.0e-12 {
        (lx / l * r, ly / l * r)
      } else {
        (r, 0.0)
      }
    }
    @spec.Shape2D::Box2(hw, hh) =>
      (if lx >= 0.0 { hw } else { -hw }, if ly >= 0.0 { hh } else { -hh })
    @spec.Shape2D::Capsule2(r, hh) => {
      let cy = if ly >= 0.0 { hh } else { -hh }
      let l = (lx * lx + ly * ly).sqrt()
      if l > 1.0e-12 {
        (lx / l * r, cy + ly / l * r)
      } else {
        (r, cy)
      }
    }
    @spec.Shape2D::Segment2(x1, y1, x2, y2) =>
      if dot2(x1, y1, lx, ly) >= dot2(x2, y2, lx, ly) {
        (x1, y1)
      } else {
        (x2, y2)
      }
    @spec.Shape2D::Poly2(vs) => {
      if vs.length() == 0 {
        return (b.x, b.y)
      }
      let mut best = vs[0]
      let mut best_d = dot2(best.0, best.1, lx, ly)
      for i = 1; i < vs.length(); i = i + 1 {
        let d = dot2(vs[i].0, vs[i].1, lx, ly)
        if d > best_d {
          best_d = d
          best = vs[i]
        }
      }
      best
    }
  }
  let (wx, wy) = rot2(px, py, b.rot)
  (b.x + wx, b.y + wy)
}

///|
fn mink_diff2(
  a : Body2D,
  b : Body2D,
  dx : Double,
  dy : Double,
) -> (Double, Double) {
  let pa = support2_body(a, dx, dy)
  let pb = support2_body(b, -dx, -dy)
  (pa.0 - pb.0, pa.1 - pb.1)
}

///|
/// General 2D GJK intersection test between two convex bodies.
pub fn gjk2_intersect(a : Body2D, b : Body2D) -> Bool {
  let mut dx = b.x - a.x
  let mut dy = b.y - a.y
  if dx * dx + dy * dy < 1.0e-16 {
    dx = 1.0
    dy = 0.0
  }
  let simplex : Array[(Double, Double)] = []
  let s0 = mink_diff2(a, b, dx, dy)
  simplex.push(s0)
  dx = -s0.0
  dy = -s0.1
  for _iter = 0; _iter < 24; _iter = _iter + 1 {
    if dx * dx + dy * dy < 1.0e-16 {
      return true
    }
    let p = mink_diff2(a, b, dx, dy)
    if dot2(p.0, p.1, dx, dy) < 0.0 {
      return false
    }
    simplex.push(p)
    if simplex.length() == 2 {
      let ax = simplex[1].0
      let ay = simplex[1].1
      let abx = simplex[0].0 - ax
      let aby = simplex[0].1 - ay
      let aox = -ax
      let aoy = -ay
      let c = cross2(abx, aby, aox, aoy)
      if c.abs() < 1.0e-14 {
        dx = -aby
        dy = abx
      } else {
        // triple(ab, ao, ab) = ab*(ab.ao) - ao*(ab.ab) -> perpendicular toward origin
        let tx = -aby * c
        let ty = abx * c
        dx = tx
        dy = ty
      }
    } else if simplex.length() == 3 {
      let ax = simplex[2].0
      let ay = simplex[2].1
      let bx = simplex[1].0
      let by = simplex[1].1
      let cx = simplex[0].0
      let cy = simplex[0].1
      let abx = bx - ax
      let aby = by - ay
      let acx = cx - ax
      let acy = cy - ay
      let aox = -ax
      let aoy = -ay
      let ori = cross2(abx, aby, acx, acy)
      let ab_perp_x = if ori > 0.0 { aby } else { -aby }
      let ab_perp_y = if ori > 0.0 { -abx } else { abx }
      let ac_perp_x = if ori > 0.0 { -acy } else { acy }
      let ac_perp_y = if ori > 0.0 { acx } else { -acx }
      if dot2(ab_perp_x, ab_perp_y, aox, aoy) > 0.0 {
        let _ = simplex.remove(0)
        dx = ab_perp_x
        dy = ab_perp_y
      } else if dot2(ac_perp_x, ac_perp_y, aox, aoy) > 0.0 {
        let _ = simplex.remove(1)
        dx = ac_perp_x
        dy = ac_perp_y
      } else {
        return true
      }
    }
  }
  false
}

///|
/// General 2D GJK intersection test for custom `&@spec.Support2` shapes.
pub fn gjk2_support(
  sa : &@spec.Support2,
  ax : Double,
  ay : Double,
  ar : Double,
  sb : &@spec.Support2,
  bx : Double,
  by : Double,
  br : Double,
) -> Bool {
  let supp = (dx : Double, dy : Double) => {
    let (lax, lay) = rot2(dx, dy, -ar)
    let (pax, pay) = sa.support2(lax, lay)
    let (wax, way) = rot2(pax, pay, ar)
    let (lbx, lby) = rot2(-dx, -dy, -br)
    let (pbx, pby) = sb.support2(lbx, lby)
    let (wbx, wby) = rot2(pbx, pby, br)
    (ax + wax - (bx + wbx), ay + way - (by + wby))
  }
  let mut dx = bx - ax
  let mut dy = by - ay
  if dx * dx + dy * dy < 1.0e-16 {
    dx = 1.0
    dy = 0.0
  }
  let simplex : Array[(Double, Double)] = []
  let s0 = supp(dx, dy)
  simplex.push(s0)
  dx = -s0.0
  dy = -s0.1
  for _iter = 0; _iter < 24; _iter = _iter + 1 {
    let p = supp(dx, dy)
    if dot2(p.0, p.1, dx, dy) < 0.0 {
      return false
    }
    simplex.push(p)
    if simplex.length() == 2 {
      let abx = simplex[0].0 - simplex[1].0
      let aby = simplex[0].1 - simplex[1].1
      let aox = -simplex[1].0
      let aoy = -simplex[1].1
      let c = cross2(abx, aby, aox, aoy)
      dx = if c >= 0.0 { -aby } else { aby }
      dy = if c >= 0.0 { abx } else { -abx }
    } else if simplex.length() == 3 {
      let a0 = simplex[2]
      let b0 = simplex[1]
      let c0 = simplex[0]
      let abx = b0.0 - a0.0
      let aby = b0.1 - a0.1
      let acx = c0.0 - a0.0
      let acy = c0.1 - a0.1
      let aox = -a0.0
      let aoy = -a0.1
      let ori = cross2(abx, aby, acx, acy)
      let abpx = if ori > 0.0 { aby } else { -aby }
      let abpy = if ori > 0.0 { -abx } else { abx }
      let acpx = if ori > 0.0 { -acy } else { acy }
      let acpy = if ori > 0.0 { acx } else { -acx }
      if dot2(abpx, abpy, aox, aoy) > 0.0 {
        let _ = simplex.remove(0)
        dx = abpx
        dy = abpy
      } else if dot2(acpx, acpy, aox, aoy) > 0.0 {
        let _ = simplex.remove(1)
        dx = acpx
        dy = acpy
      } else {
        return true
      }
    }
  }
  false
}

///|
fn epa2(i : Int32, j : Int32, a : Body2D, b : Body2D) -> @spec.Contact2D? {
  // Sample 12 directions uniformly and take the minimum penetration axis
  // (deterministic, allocation-light, exact for axis-aligned and good fallback for arbitrary convex shapes).
  let mut min_pen = 1.0e30
  let mut best_nx = 0.0
  let mut best_ny = 1.0
  let steps = 16
  let pi2 = 6.283185307179586
  for k = 0; k < steps; k = k + 1 {
    let ang = pi2 * k.to_double() / steps.to_double()
    let nx = @math.cos(ang)
    let ny = @math.sin(ang)
    let pa = support2_body(a, nx, ny)
    let pb = support2_body(b, -nx, -ny)
    let pen = dot2(pa.0 - pb.0, pa.1 - pb.1, nx, ny)
    if pen <= 0.0 {
      return None
    }
    if pen < min_pen {
      min_pen = pen
      best_nx = nx
      best_ny = ny
    }
  }
  Some({ a: i, b: j, nx: best_nx, ny: best_ny, penetration: min_pen, })
}

///|
/// Narrow-phase 2D contact detection between two bodies.
/// Fast analytical paths for circles and axis-aligned boxes; SAT/GJK+EPA for
/// rotated boxes, capsules, segments, and convex polygons.
pub fn collide_2d(
  i : Int32,
  j : Int32,
  a : Body2D,
  b : Body2D,
) -> @spec.Contact2D? {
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
      let (lx, ly) = rot2(a.x - b.x, a.y - b.y, -b.rot)
      let cx = clamp(lx, -hw, hw)
      let cy = clamp(ly, -hh, hh)
      let dx = cx - lx
      let dy = cy - ly
      let d2 = dx * dx + dy * dy
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          let (nx, ny) = rot2(dx / d, dy / d, b.rot)
          Some({ a: i, b: j, nx, ny, penetration: r - d, })
        } else {
          let (nx, ny) = rot2(0.0, -1.0, b.rot)
          Some({ a: i, b: j, nx, ny, penetration: r, })
        }
      }
    }
    (@spec.Shape2D::Box2(hw, hh), @spec.Shape2D::Circle(r)) => {
      let (lx, ly) = rot2(b.x - a.x, b.y - a.y, -a.rot)
      let cx = clamp(lx, -hw, hw)
      let cy = clamp(ly, -hh, hh)
      let dx = lx - cx
      let dy = ly - cy
      let d2 = dx * dx + dy * dy
      if d2 >= r * r {
        None
      } else {
        let d = d2.sqrt()
        if d > 1.0e-12 {
          let (nx, ny) = rot2(dx / d, dy / d, a.rot)
          Some({ a: i, b: j, nx, ny, penetration: r - d, })
        } else {
          let (nx, ny) = rot2(0.0, 1.0, a.rot)
          Some({ a: i, b: j, nx, ny, penetration: r, })
        }
      }
    }
    (@spec.Shape2D::Box2(hwa, hha), @spec.Shape2D::Box2(hwb, hhb)) =>
      if a.rot.abs() < 1.0e-9 && b.rot.abs() < 1.0e-9 {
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
          Some({
            a: i,
            b: j,
            nx: if dx < 0.0 {
              -1.0
            } else {
              1.0
            },
            ny: 0.0,
            penetration: px,
          })
        } else {
          Some({
            a: i,
            b: j,
            nx: 0.0,
            ny: if dy < 0.0 {
              -1.0
            } else {
              1.0
            },
            penetration: py,
          })
        }
      } else {
        let axes = [
          rot2(1.0, 0.0, a.rot),
          rot2(0.0, 1.0, a.rot),
          rot2(1.0, 0.0, b.rot),
          rot2(0.0, 1.0, b.rot),
        ]
        let mut min_pen = 1.0e30
        let mut best_nx = 0.0
        let mut best_ny = 1.0
        let dx = b.x - a.x
        let dy = b.y - a.y
        for ax in axes {
          let (nx, ny) = ax
          let pa = support2_body(a, nx, ny)
          let pb = support2_body(b, -nx, -ny)
          let pen = dot2(pa.0 - pb.0, pa.1 - pb.1, nx, ny)
          if pen <= 0.0 {
            return None
          }
          if pen < min_pen {
            min_pen = pen
            let sign = if dot2(dx, dy, nx, ny) < 0.0 { -1.0 } else { 1.0 }
            best_nx = nx * sign
            best_ny = ny * sign
          }
        }
        Some({ a: i, b: j, nx: best_nx, ny: best_ny, penetration: min_pen, })
      }
    _ => if gjk2_intersect(a, b) { epa2(i, j, a, b) } else { None }
  }
}
