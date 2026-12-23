///|
/// Integrate all 3D body velocities and positions in parallel via `par_for`.
///
/// The schedule is resolved by `@moonsync/par`; `schedule` defaults to
/// `Static` and `grain` to `16` work items per chunk. Every dynamic body is
/// updated exactly as the serial integration would update it, so the result
/// is bit-identical across schedules and worker counts.
pub fn World3D::integrate_parallel(
  self : World3D,
  dt : Double,
  schedule~ : @par.ParSchedule = Static,
  grain~ : Int32 = 16,
) -> Unit {
  let n = self.bodies.length()
  if n == 0 {
    return
  }
  @par.par_for(n, schedule~, grain~, i => {
    let b = self.bodies[i]
    match b.kind {
      @spec.BodyKind::Dynamic => {
        b.vx += self.gx * dt
        b.vy += self.gy * dt
        b.vz += self.gz * dt
        b.x += b.vx * dt
        b.y += b.vy * dt
        b.z += b.vz * dt
      }
      @spec.BodyKind::Kinematic => {
        b.x += b.vx * dt
        b.y += b.vy * dt
        b.z += b.vz * dt
      }
      @spec.BodyKind::Static => ()
    }
  })
}

///|
/// Compute total 3D kinetic energy deterministically across worker counts
/// with `par_reduce_det`.
///
/// `workers` defaults to `4`. The reduction order is fixed by the parallel
/// primitive, so every worker count returns the same bits.
pub fn World3D::kinetic_energy_det(
  self : World3D,
  workers~ : Int32 = 4,
) -> Double {
  let energies : Array[Double] = Array::make(self.bodies.length(), 0.0)
  for i in 0..<self.bodies.length() {
    let b = self.bodies[i]
    if b.inv_mass > 0.0 {
      let mass = 1.0 / b.inv_mass
      energies[i] = 0.5 * mass * (b.vx * b.vx + b.vy * b.vy + b.vz * b.vz)
    }
  }
  @par.par_reduce_det(energies[:], workers~)
}
