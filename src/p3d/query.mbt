///|
/// Cast a 3D ray against the world, returning the nearest hit within `max_t`.
pub fn World3D::raycast(
  self : World3D,
  ox : Double,
  oy : Double,
  oz : Double,
  dx : Double,
  dy : Double,
  dz : Double,
  max_t~ : Double = 1.0e6,
  filter~ : @spec.QueryFilter = @spec.QueryFilter::all(),
) -> @spec.RayHit3? {
  let mut best : @spec.RayHit3? = None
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
      @spec.Shape3D::Sphere(r) =>
        match raycast_sphere(ox, oy, oz, dx, dy, dz, b.x, b.y, b.z, r) {
          Some(t) if t <= best_t => {
            best_t = t
            let hx = ox + dx * t
            let hy = oy + dy * t
            let hz = oz + dz * t
            let lx = hx - b.x
            let ly = hy - b.y
            let lz = hz - b.z
            let l = (lx * lx + ly * ly + lz * lz).sqrt()
            let (nx, ny, nz) = if l > 1.0e-12 {
              (lx / l, ly / l, lz / l)
            } else {
              (0.0, 1.0, 0.0)
            }
            best = Some({ body: i, t, x: hx, y: hy, z: hz, nx, ny, nz, })
          }
          _ => ()
        }
      _ => {
        let box = body_aabb3(b)
        let mut tmin = 0.0
        let mut tmax = best_t
        let mut nx = 0.0
        let mut ny = 0.0
        let mut nz = 0.0
        let slab = (
          o : Double,
          d : Double,
          lo : Double,
          hi : Double,
          ax : Double,
          ay : Double,
          az : Double,
        ) => {
          if d.abs() < 1.0e-12 {
            return o >= lo && o <= hi
          }
          let inv = 1.0 / d
          let mut t1 = (lo - o) * inv
          let mut t2 = (hi - o) * inv
          let mut s = -1.0
          if t1 > t2 {
            let tmp = t1
            t1 = t2
            t2 = tmp
            s = 1.0
          }
          if t1 > tmin {
            tmin = t1
            nx = ax * s
            ny = ay * s
            nz = az * s
          }
          if t2 < tmax {
            tmax = t2
          }
          tmin <= tmax
        }
        if slab(
            ox,
            dx,
            box.min.x.to_double(),
            box.max.x.to_double(),
            1.0,
            0.0,
            0.0,
          ) &&
          slab(
            oy,
            dy,
            box.min.y.to_double(),
            box.max.y.to_double(),
            0.0,
            1.0,
            0.0,
          ) &&
          slab(
            oz,
            dz,
            box.min.z.to_double(),
            box.max.z.to_double(),
            0.0,
            0.0,
            1.0,
          ) &&
          tmin <= best_t {
          best_t = tmin
          best = Some({
            body: i,
            t: tmin,
            x: ox + dx * tmin,
            y: oy + dy * tmin,
            z: oz + dz * tmin,
            nx,
            ny,
            nz,
          })
        }
      }
    }
  }
  best
}

///|
/// Return all body indices whose AABBs overlap `area`.
pub fn World3D::overlap_aabb(
  self : World3D,
  area : @moonmath.Aabb3,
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
    let box = body_aabb3(b)
    if box.min.x <= area.max.x &&
      box.max.x >= area.min.x &&
      box.min.y <= area.max.y &&
      box.max.y >= area.min.y &&
      box.min.z <= area.max.z &&
      box.max.z >= area.min.z {
      out.push(i)
    }
  }
  out
}
