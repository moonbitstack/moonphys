///|
/// Deterministic Union-Find for 3D constraint islands.
pub(all) struct UnionFind3 {
  parent : Array[Int32]
}

///|
/// Create a `UnionFind3` of size `n`.
pub fn UnionFind3::new(n : Int32) -> UnionFind3 {
  { parent: Array::makei(n, fn(i) { i }), }
}

///|
/// Find canonical root of `x`.
pub fn UnionFind3::find(self : UnionFind3, x : Int32) -> Int32 {
  let mut r = x
  while self.parent[r] != r {
    r = self.parent[r]
  }
  let mut cur = x
  while self.parent[cur] != r {
    let next = self.parent[cur]
    self.parent[cur] = r
    cur = next
  }
  r
}

///|
/// Deterministically unite `a` and `b` using the smaller index as root.
pub fn UnionFind3::unite(self : UnionFind3, a : Int32, b : Int32) -> Unit {
  let ra = self.find(a)
  let rb = self.find(b)
  if ra == rb {
    return
  }
  if ra < rb {
    self.parent[rb] = ra
  } else {
    self.parent[ra] = rb
  }
}

///|
/// Solve a 3D contact with restitution impulse, Coulomb friction cone, and
/// positional correction.
fn solve_contact3(
  a : Body3D,
  b : Body3D,
  c : @spec.Contact3D,
  corr_factor : Double,
) -> Unit {
  let inv_sum = a.inv_mass + b.inv_mass
  if inv_sum <= 0.0 {
    return
  }
  let rvx = b.vx - a.vx
  let rvy = b.vy - a.vy
  let rvz = b.vz - a.vz
  let vn = rvx * c.nx + rvy * c.ny + rvz * c.nz
  if vn < 0.0 {
    let e = if a.material.restitution > b.material.restitution {
      a.material.restitution
    } else {
      b.material.restitution
    }
    let j_imp = -(1.0 + e) * vn / inv_sum
    a.vx -= j_imp * a.inv_mass * c.nx
    a.vy -= j_imp * a.inv_mass * c.ny
    a.vz -= j_imp * a.inv_mass * c.nz
    b.vx += j_imp * b.inv_mass * c.nx
    b.vy += j_imp * b.inv_mass * c.ny
    b.vz += j_imp * b.inv_mass * c.nz

    let mu = (a.material.friction * b.material.friction).sqrt()
    if mu > 0.0 {
      let nrvx = b.vx - a.vx
      let nrvy = b.vy - a.vy
      let nrvz = b.vz - a.vz
      let nvn = nrvx * c.nx + nrvy * c.ny + nrvz * c.nz
      let tvx = nrvx - nvn * c.nx
      let tvy = nrvy - nvn * c.ny
      let tvz = nrvz - nvn * c.nz
      let tl = (tvx * tvx + tvy * tvy + tvz * tvz).sqrt()
      if tl > 1.0e-12 {
        let tx = tvx / tl
        let ty = tvy / tl
        let tz = tvz / tl
        let jt = clamp(-tl / inv_sum, -mu * j_imp, mu * j_imp)
        a.vx -= jt * a.inv_mass * tx
        a.vy -= jt * a.inv_mass * ty
        a.vz -= jt * a.inv_mass * tz
        b.vx += jt * b.inv_mass * tx
        b.vy += jt * b.inv_mass * ty
        b.vz += jt * b.inv_mass * tz
      }
    }
  }
  let corr = c.penetration * corr_factor / inv_sum
  a.x -= corr * a.inv_mass * c.nx
  a.y -= corr * a.inv_mass * c.ny
  a.z -= corr * a.inv_mass * c.nz
  b.x += corr * b.inv_mass * c.nx
  b.y += corr * b.inv_mass * c.ny
  b.z += corr * b.inv_mass * c.nz
}

///|
/// Update sleep timers across dynamic 3D bodies grouped by constraint island.
fn update_islands3(
  bodies : Array[Body3D],
  contacts : Array[@spec.Contact3D],
  cfg : @spec.SolverConfig,
  dt : Double,
) -> Unit {
  let n = bodies.length()
  if n == 0 {
    return
  }
  let uf = UnionFind3::new(n)
  for c in contacts {
    if bodies[c.a].kind == @spec.BodyKind::Dynamic &&
      bodies[c.b].kind == @spec.BodyKind::Dynamic {
      uf.unite(c.a, c.b)
    }
  }
  let lin2 = cfg.sleep_lin * cfg.sleep_lin
  let ang2 = cfg.sleep_ang * cfg.sleep_ang
  let awake_root : Array[Bool] = Array::make(n, false)
  for i = 0; i < n; i = i + 1 {
    let b = bodies[i]
    if b.kind != @spec.BodyKind::Dynamic {
      continue
    }
    let v2 = b.vx * b.vx + b.vy * b.vy + b.vz * b.vz
    let w2 = b.wx * b.wx + b.wy * b.wy + b.wz * b.wz
    if v2 <= lin2 && w2 <= ang2 {
      b.sleep_time += dt
    } else {
      b.sleep_time = 0.0
      b.sleeping = false
      awake_root[uf.find(i)] = true
    }
  }
  for i = 0; i < n; i = i + 1 {
    let b = bodies[i]
    if b.kind != @spec.BodyKind::Dynamic {
      continue
    }
    if awake_root[uf.find(i)] {
      b.sleeping = false
      b.sleep_time = 0.0
    } else if b.sleep_time >= cfg.sleep_time {
      b.sleeping = true
      b.vx = 0.0
      b.vy = 0.0
      b.vz = 0.0
      b.wx = 0.0
      b.wy = 0.0
      b.wz = 0.0
    }
  }
}
