///|
/// A single XPBD particle with position, previous position, velocity, and
/// inverse mass (`0.0` for pinned anchors).
#derive(Eq, Debug)
pub(all) struct XpbdParticle {
  mut x : Double
  mut y : Double
  mut z : Double
  mut px : Double
  mut py : Double
  mut pz : Double
  mut vx : Double
  mut vy : Double
  mut vz : Double
  inv_mass : Double
}

///|
/// Distance constraint with physical compliance `alpha` (`m/N`).
/// Scaled per substep as `alpha_tilde = alpha / (dt * dt)`.
#derive(Eq, Debug)
pub(all) struct XpbdDistance {
  a : Int32
  b : Int32
  rest_len : Double
  compliance : Double
  mut lambda : Double
}

///|
/// Substepped XPBD soft-body world for ropes and cloth.
#derive(Eq, Debug)
pub(all) struct XpbdWorld {
  gx : Double
  gy : Double
  gz : Double
  particles : Array[XpbdParticle]
  constraints : Array[XpbdDistance]
}

///|
/// Create an empty XPBD world.
pub fn XpbdWorld::new(
  gx~ : Double = 0.0,
  gy~ : Double = -9.80665,
  gz~ : Double = 0.0,
) -> XpbdWorld {
  { gx, gy, gz, particles: [], constraints: [], }
}

///|
/// Add a particle and return its index.
pub fn XpbdWorld::add_particle(
  self : XpbdWorld,
  x : Double,
  y : Double,
  z : Double,
  mass : Double,
) -> Int32 {
  let id = self.particles.length()
  let inv_mass = if mass > 0.0 { 1.0 / mass } else { 0.0 }
  self.particles.push({
    x,
    y,
    z,
    px: x,
    py: y,
    pz: z,
    vx: 0.0,
    vy: 0.0,
    vz: 0.0,
    inv_mass,
  })
  id
}

///|
/// Add a distance constraint between particles `a` and `b`.
pub fn XpbdWorld::add_distance(
  self : XpbdWorld,
  a : Int32,
  b : Int32,
  rest_len : Double,
  compliance~ : Double = 0.0,
) -> Unit {
  self.constraints.push({ a, b, rest_len, compliance, lambda: 0.0, })
}

///|
/// Advance the XPBD world by `dt` using `substeps` substep-invariant updates.
pub fn XpbdWorld::step(
  self : XpbdWorld,
  dt : Double,
  substeps~ : Int32 = 8,
) -> Unit {
  if substeps <= 0 || dt <= 0.0 {
    return
  }
  let h = dt / substeps.to_double()
  let h2 = h * h
  for _s = 0; _s < substeps; _s = _s + 1 {
    for p in self.particles {
      if p.inv_mass <= 0.0 {
        continue
      }
      p.vx += self.gx * h
      p.vy += self.gy * h
      p.vz += self.gz * h
      p.px = p.x
      p.py = p.y
      p.pz = p.z
      p.x += p.vx * h
      p.y += p.vy * h
      p.z += p.vz * h
    }
    for c in self.constraints {
      c.lambda = 0.0
    }
    for c in self.constraints {
      let pa = self.particles[c.a]
      let pb = self.particles[c.b]
      let wsum = pa.inv_mass + pb.inv_mass
      if wsum <= 0.0 {
        continue
      }
      let dx = pb.x - pa.x
      let dy = pb.y - pa.y
      let dz = pb.z - pa.z
      let d = (dx * dx + dy * dy + dz * dz).sqrt()
      if d <= 1.0e-12 {
        continue
      }
      let alpha_tilde = c.compliance / h2
      let err = d - c.rest_len
      let dlambda = (-err - alpha_tilde * c.lambda) / (wsum + alpha_tilde)
      c.lambda += dlambda
      let nx = dx / d
      let ny = dy / d
      let nz = dz / d
      pa.x -= dlambda * pa.inv_mass * nx
      pa.y -= dlambda * pa.inv_mass * ny
      pa.z -= dlambda * pa.inv_mass * nz
      pb.x += dlambda * pb.inv_mass * nx
      pb.y += dlambda * pb.inv_mass * ny
      pb.z += dlambda * pb.inv_mass * nz
    }
    for p in self.particles {
      if p.inv_mass <= 0.0 {
        continue
      }
      p.vx = (p.x - p.px) / h
      p.vy = (p.y - p.py) / h
      p.vz = (p.z - p.pz) / h
    }
  }
}

///|
/// Construct a pinned 1D rope chain of `segments + 1` particles.
pub fn XpbdWorld::rope(
  count : Int32,
  seg_len : Double,
  compliance~ : Double = 0.001,
) -> XpbdWorld {
  let w = XpbdWorld::new()
  if count <= 0 {
    return w
  }
  for i = 0; i < count; i = i + 1 {
    let mass = if i == 0 { 0.0 } else { 1.0 }
    let _ = w.add_particle(i.to_double() * seg_len, 0.0, 0.0, mass)
  }
  for i = 0; i < count - 1; i = i + 1 {
    w.add_distance(i, i + 1, seg_len, compliance~)
  }
  w
}

///|
/// Construct a pinned 2D cloth grid with structural and shear distance links.
pub fn XpbdWorld::cloth(
  rows : Int32,
  cols : Int32,
  spacing : Double,
  compliance~ : Double = 0.001,
) -> XpbdWorld {
  let w = XpbdWorld::new()
  for r = 0; r < rows; r = r + 1 {
    for c = 0; c < cols; c = c + 1 {
      let mass = if r == 0 && (c == 0 || c == cols - 1) { 0.0 } else { 1.0 }
      let _ = w.add_particle(
        c.to_double() * spacing,
        -r.to_double() * spacing,
        0.0,
        mass,
      )
    }
  }
  let idx = (r : Int32, c : Int32) => r * cols + c
  let diag = spacing * 2.0.sqrt()
  for r = 0; r < rows; r = r + 1 {
    for c = 0; c < cols; c = c + 1 {
      if c + 1 < cols {
        w.add_distance(idx(r, c), idx(r, c + 1), spacing, compliance~)
      }
      if r + 1 < rows {
        w.add_distance(idx(r, c), idx(r + 1, c), spacing, compliance~)
      }
      if r + 1 < rows && c + 1 < cols {
        w.add_distance(idx(r, c), idx(r + 1, c + 1), diag, compliance~)
        w.add_distance(idx(r + 1, c), idx(r, c + 1), diag, compliance~)
      }
    }
  }
  w
}
