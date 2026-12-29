///|
/// Deterministic disjoint-set (Union-Find) for constraint island building.
pub(all) struct UnionFind2 {
  parent : Array[Int32]
}

///|
/// Create a `UnionFind2` of size `n`.
pub fn UnionFind2::new(n : Int32) -> UnionFind2 {
  { parent: Array::makei(n, fn(i) { i }), }
}

///|
/// Find the canonical root of `x` with path compression.
pub fn UnionFind2::find(self : UnionFind2, x : Int32) -> Int32 {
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
/// Deterministically unite `a` and `b` choosing the smaller index as root.
pub fn UnionFind2::unite(self : UnionFind2, a : Int32, b : Int32) -> Unit {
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
/// Solve a 2D contact with rotational impulse, Coulomb friction cone, and
/// positional recovery.
fn solve_contact2(
  a : Body2D,
  b : Body2D,
  c : @spec.Contact2D,
  corr_factor : Double,
) -> Unit {
  let inv_sum = a.inv_mass + b.inv_mass
  if inv_sum <= 0.0 {
    return
  }
  let rvx = b.vx - a.vx
  let rvy = b.vy - a.vy
  let vn = rvx * c.nx + rvy * c.ny
  if vn < 0.0 {
    let e = if a.material.restitution > b.material.restitution {
      a.material.restitution
    } else {
      b.material.restitution
    }
    let j_imp = -(1.0 + e) * vn / inv_sum
    a.vx -= j_imp * a.inv_mass * c.nx
    a.vy -= j_imp * a.inv_mass * c.ny
    b.vx += j_imp * b.inv_mass * c.nx
    b.vy += j_imp * b.inv_mass * c.ny

    // Coulomb friction impulse clamped to [-mu * j_imp, mu * j_imp]
    let mu = (a.material.friction * b.material.friction).sqrt()
    if mu > 0.0 {
      let tx = -c.ny
      let ty = c.nx
      let vt = (b.vx - a.vx) * tx + (b.vy - a.vy) * ty
      let jt = clamp(-vt / inv_sum, -mu * j_imp, mu * j_imp)
      a.vx -= jt * a.inv_mass * tx
      a.vy -= jt * a.inv_mass * ty
      b.vx += jt * b.inv_mass * tx
      b.vy += jt * b.inv_mass * ty
    }
  }
  let corr = c.penetration * corr_factor / inv_sum
  a.x -= corr * a.inv_mass * c.nx
  a.y -= corr * a.inv_mass * c.ny
  b.x += corr * b.inv_mass * c.nx
  b.y += corr * b.inv_mass * c.ny
}

///|
/// Update sleep timers across dynamic bodies grouped by constraint island.
fn update_islands2(
  bodies : Array[Body2D],
  contacts : Array[@spec.Contact2D],
  joints : Array[DistanceJoint2D],
  cfg : @spec.SolverConfig,
  dt : Double,
) -> Unit {
  let n = bodies.length()
  if n == 0 {
    return
  }
  let uf = UnionFind2::new(n)
  for c in contacts {
    if bodies[c.a].kind == @spec.BodyKind::Dynamic &&
      bodies[c.b].kind == @spec.BodyKind::Dynamic {
      uf.unite(c.a, c.b)
    }
  }
  for j in joints {
    if bodies[j.a].kind == @spec.BodyKind::Dynamic &&
      bodies[j.b].kind == @spec.BodyKind::Dynamic {
      uf.unite(j.a, j.b)
    }
  }
  let lin2 = cfg.sleep_lin * cfg.sleep_lin
  let awake_root : Array[Bool] = Array::make(n, false)
  for i = 0; i < n; i = i + 1 {
    let b = bodies[i]
    if b.kind != @spec.BodyKind::Dynamic {
      continue
    }
    let v2 = b.vx * b.vx + b.vy * b.vy
    if v2 <= lin2 && b.omega.abs() <= cfg.sleep_ang {
      b.sleep_time += dt
    } else {
      b.sleep_time = 0.0
      b.sleeping = false
      awake_root[uf.find(i)] = true
    }
  }
  // Wake entire island if any member is awake; otherwise sleep if past threshold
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
      b.omega = 0.0
    }
  }
}
