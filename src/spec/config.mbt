///|
/// Generational handle addressing a rigid body slot.
#derive(Eq, Debug)
pub(all) struct BodyHandle {
  index : Int32
  gen : UInt32
}

///|
/// Generational handle addressing a joint slot.
#derive(Eq, Debug)
pub(all) struct JointHandle {
  index : Int32
  gen : UInt32
}

///|
/// Typed error surfaced by physics configuration and limit checks.
#derive(Eq, Debug)
pub(all) suberror PhysError {
  InvalidMass(String)
  InvalidShape(String)
  InvalidStep(String)
  LimitExceeded(String)
}

///|
/// Solver tuning parameters and memory guardrails.
#derive(Eq, Debug)
pub(all) struct SolverConfig {
  dt : Double
  substeps : Int32
  vel_iters : Int32
  hertz : Double
  zeta : Double
  speculative_margin : Double
  sleep_lin : Double
  sleep_ang : Double
  sleep_time : Double
  max_bodies : Int32
  max_contacts : Int32
  max_joints : Int32
}

///|
/// Balanced default solver configuration (60 Hz, TGS soft step 30 Hz, critical damping).
pub fn SolverConfig::default() -> SolverConfig {
  {
    dt: 1.0 / 60.0,
    substeps: 1,
    vel_iters: 8,
    hertz: 30.0,
    zeta: 1.0,
    speculative_margin: 0.02,
    sleep_lin: 0.05,
    sleep_ang: 0.05,
    sleep_time: 0.5,
    max_bodies: 65536,
    max_contacts: 262144,
    max_joints: 65536,
  }
}

///|
/// Resolve solver parameters using `preset < config < flat` precedence.
pub fn SolverConfig::resolve(
  preset~ : SolverConfig = SolverConfig::default(),
  dt? : Double,
  substeps? : Int32,
  vel_iters? : Int32,
  hertz? : Double,
  zeta? : Double,
  speculative_margin? : Double,
  sleep_lin? : Double,
  sleep_ang? : Double,
  sleep_time? : Double,
  max_bodies? : Int32,
  max_contacts? : Int32,
  max_joints? : Int32,
) -> SolverConfig {
  let pick_d = (base : Double, ov : Double?) => {
    match ov {
      Some(v) => v
      None => base
    }
  }
  let pick_i = (base : Int32, ov : Int32?) => {
    match ov {
      Some(v) => v
      None => base
    }
  }
  {
    dt: pick_d(preset.dt, dt),
    substeps: pick_i(preset.substeps, substeps),
    vel_iters: pick_i(preset.vel_iters, vel_iters),
    hertz: pick_d(preset.hertz, hertz),
    zeta: pick_d(preset.zeta, zeta),
    speculative_margin: pick_d(preset.speculative_margin, speculative_margin),
    sleep_lin: pick_d(preset.sleep_lin, sleep_lin),
    sleep_ang: pick_d(preset.sleep_ang, sleep_ang),
    sleep_time: pick_d(preset.sleep_time, sleep_time),
    max_bodies: pick_i(preset.max_bodies, max_bodies),
    max_contacts: pick_i(preset.max_contacts, max_contacts),
    max_joints: pick_i(preset.max_joints, max_joints),
  }
}

///|
/// Validate solver limits before stepping or adding entities.
pub fn SolverConfig::check_body_limit(
  self : SolverConfig,
  count : Int32,
) -> Unit raise PhysError {
  if count >= self.max_bodies {
    raise LimitExceeded("body count exceeds max_bodies")
  }
}

///|
/// Compute Box2D v3 TGS soft-constraint coefficients `(mass_scale, impulse_scale, bias_rate)`.
pub fn soft_constraint(
  hertz : Double,
  zeta : Double,
  dt : Double,
) -> (Double, Double, Double) {
  if hertz <= 0.0 || dt <= 0.0 {
    return (1.0, 0.0, 0.0)
  }
  let omega = 2.0 * 3.141592653589793 * hertz
  let a1 = 2.0 * zeta + dt * omega
  let a2 = dt * omega * a1
  let a3 = 1.0 / (1.0 + a2)
  let bias_rate = omega / a1
  let mass_scale = a2 * a3
  let impulse_scale = a3
  (mass_scale, impulse_scale, bias_rate)
}
