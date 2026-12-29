///|
/// A deterministic 3D physics world: gravity, ordered bodies, joints,
/// solver config, and event streams.
#derive(Eq, Debug)
pub(all) struct World3D {
  gx : Double
  gy : Double
  gz : Double
  bodies : Array[Body3D]
  joints : Array[Joint3D]
  mut config : @spec.SolverConfig
  mut accum : Double
  events : Array[@spec.ContactEvent]
  sensors : Array[@spec.SensorEvent]
  prev_pairs : Array[(Int32, Int32)]
}

///|
/// Create an empty world. Gravity defaults to earth gravity along `-y`
/// (`0.0`, `-9.80665`, `0.0`).
pub fn World3D::new(
  gx~ : Double = 0.0,
  gy~ : Double = -9.80665,
  gz~ : Double = 0.0,
  config~ : @spec.SolverConfig = @spec.SolverConfig::default(),
) -> World3D {
  {
    gx,
    gy,
    gz,
    bodies: [],
    joints: [],
    config,
    accum: 0.0,
    events: [],
    sensors: [],
    prev_pairs: [],
  }
}

///|
/// Append `body` and return its index.
pub fn World3D::add_body(self : World3D, b : Body3D) -> Int32 {
  let id = self.bodies.length()
  self.bodies.push(b)
  id
}

///|
/// Add a 3D mechanical joint to the world.
pub fn World3D::add_joint(self : World3D, j : Joint3D) -> Unit {
  self.joints.push(j)
}

///|
fn has_pair3(pairs : Array[(Int32, Int32)], p : (Int32, Int32)) -> Bool {
  for q in pairs {
    if q == p {
      return true
    }
  }
  false
}

///|
/// Advance the world by one fixed timestep `dt`.
pub fn World3D::step_with_hooks(
  self : World3D,
  dt : Double,
  filter~ : &@spec.ContactFilter = @spec.AllowAllFilter::new(),
  modifier~ : &@spec.ContactModify = @spec.NoopContactModify::new(),
) -> Unit {
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic =>
        if !b.sleeping {
          b.vx += self.gx * b.gravity_scale * dt
          b.vy += self.gy * b.gravity_scale * dt
          b.vz += self.gz * b.gravity_scale * dt
          if b.lin_damping > 0.0 {
            let f = clamp(1.0 - b.lin_damping * dt, 0.0, 1.0)
            b.vx *= f
            b.vy *= f
            b.vz *= f
          }
          if b.ang_damping > 0.0 {
            let f = clamp(1.0 - b.ang_damping * dt, 0.0, 1.0)
            b.wx *= f
            b.wy *= f
            b.wz *= f
          }
        }
      _ => ()
    }
  }
  let boxes : Array[@moonmath.Aabb3] = []
  for b in self.bodies {
    boxes.push(body_aabb3(b))
  }
  let bp = @spec.BvhBroadPhase3::new()
  let pairs = @spec.BroadPhase3::query_pairs(bp, boxes)
  let curr_pairs : Array[(Int32, Int32)] = []
  let contacts : Array[@spec.Contact3D] = []
  self.events.clear()
  self.sensors.clear()
  for pair in pairs {
    let (i, j) = pair
    let a = self.bodies[i]
    let b = self.bodies[j]
    if !a.filter.allows(b.filter) || !filter.allow_pair(i, j) {
      continue
    }
    let inv_sum = a.inv_mass + b.inv_mass
    if inv_sum <= 0.0 && !a.is_sensor && !b.is_sensor {
      continue
    }
    match collide_3d(i, j, a, b) {
      None => ()
      Some(raw) => {
        curr_pairs.push((i, j))
        let is_new = !has_pair3(self.prev_pairs, (i, j))
        if a.is_sensor || b.is_sensor {
          if is_new {
            self.sensors.push(@spec.SensorEvent::Entered(i, j))
          }
          continue
        }
        match modifier.modify3(raw) {
          None => ()
          Some(c) => {
            if is_new {
              self.events.push(@spec.ContactEvent::Started(i, j))
            } else {
              self.events.push(@spec.ContactEvent::Ongoing(i, j))
            }
            contacts.push(c)
            solve_contact3(a, b, c, 0.8)
          }
        }
      }
    }
  }
  for p in self.prev_pairs {
    if !has_pair3(curr_pairs, p) {
      let (i, j) = p
      if self.bodies[i].is_sensor || self.bodies[j].is_sensor {
        self.sensors.push(@spec.SensorEvent::Exited(i, j))
      } else {
        self.events.push(@spec.ContactEvent::Stopped(i, j))
      }
    }
  }
  self.prev_pairs.clear()
  for p in curr_pairs {
    self.prev_pairs.push(p)
  }
  for jnt in self.joints {
    solve_joint3(self.bodies, jnt, dt)
  }
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic =>
        if !b.sleeping {
          b.x += b.vx * dt
          b.y += b.vy * dt
          b.z += b.vz * dt
          integrate_quat(b, dt)
        }
      @spec.BodyKind::Kinematic => {
        b.x += b.vx * dt
        b.y += b.vy * dt
        b.z += b.vz * dt
        integrate_quat(b, dt)
      }
      @spec.BodyKind::Static => ()
    }
  }
  update_islands3(self.bodies, contacts, self.config, dt)
}

///|
/// Advance the world by one fixed timestep `dt`.
pub fn World3D::step(self : World3D, dt : Double) -> Unit {
  self.step_with_hooks(dt)
}

///|
/// Accumulate variable `frame_dt`, run fixed steps, and return alpha in `[0, 1)`.
pub fn World3D::step_accumulated(self : World3D, frame_dt : Double) -> Double {
  let fixed = if self.config.dt > 0.0 { self.config.dt } else { 1.0 / 60.0 }
  if frame_dt > 0.0 {
    self.accum += frame_dt
  }
  let mut steps = 0
  while self.accum >= fixed && steps < 8 {
    self.step(fixed)
    self.accum -= fixed
    steps += 1
  }
  clamp(self.accum / fixed, 0.0, 1.0)
}

///|
/// Deterministic FNV-1a state hash across every 3D body's position, rotation, and velocity.
pub fn World3D::state_hash(self : World3D) -> UInt64 {
  let mut h : UInt64 = 14695981039346656037UL
  let prime : UInt64 = 1099511628211UL
  for b in self.bodies {
    let vals = [
      b.x,
      b.y,
      b.z,
      b.vx,
      b.vy,
      b.vz,
      b.qx,
      b.qy,
      b.qz,
      b.qw,
      b.wx,
      b.wy,
      b.wz,
    ]
    for v in vals {
      h = (h ^ v.reinterpret_as_uint64()) * prime
    }
  }
  h
}

///|
/// Snapshot of dynamic 3D body state for rollback/replay.
#derive(Eq, Debug)
pub(all) struct WorldSnapshot3D {
  states : Array[
    (
      Double,
      Double,
      Double,
      Double,
      Double,
      Double,
      Double,
      Double,
      Double,
      Double,
      Bool,
      Double,
    ),
  ]
  accum : Double
}

///|
/// Capture a deterministic rollback snapshot of `self`.
pub fn World3D::snapshot(self : World3D) -> WorldSnapshot3D {
  let states = Array::makei(self.bodies.length(), fn(i) {
    let b = self.bodies[i]
    (
      b.x,
      b.y,
      b.z,
      b.vx,
      b.vy,
      b.vz,
      b.qx,
      b.qy,
      b.qz,
      b.qw,
      b.sleeping,
      b.sleep_time,
    )
  })
  { states, accum: self.accum, }
}

///|
/// Restore a previously captured rollback snapshot into `self`.
pub fn World3D::restore(self : World3D, snap : WorldSnapshot3D) -> Unit {
  let n = if snap.states.length() < self.bodies.length() {
    snap.states.length()
  } else {
    self.bodies.length()
  }
  for i = 0; i < n; i = i + 1 {
    let s = snap.states[i]
    let b = self.bodies[i]
    b.x = s.0
    b.y = s.1
    b.z = s.2
    b.vx = s.3
    b.vy = s.4
    b.vz = s.5
    b.qx = s.6
    b.qy = s.7
    b.qz = s.8
    b.qw = s.9
    b.sleeping = s.10
    b.sleep_time = s.11
  }
  self.accum = snap.accum
}
