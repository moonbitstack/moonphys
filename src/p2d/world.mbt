///|
/// A deterministic 2D physics world: gravity, ordered bodies, joints,
/// solver configuration, and lifecycle event streams.
#derive(Eq, Debug)
pub(all) struct World2D {
  gx : Double
  gy : Double
  bodies : Array[Body2D]
  joints : Array[DistanceJoint2D]
  joints_ext : Array[Joint2D]
  mut config : @spec.SolverConfig
  mut accum : Double
  events : Array[@spec.ContactEvent]
  sensors : Array[@spec.SensorEvent]
  prev_pairs : Array[(Int32, Int32)]
}

///|
/// Create an empty world. Gravity defaults to earth gravity along `-y`
/// (`0.0`, `-9.80665`).
pub fn World2D::new(
  gx~ : Double = 0.0,
  gy~ : Double = -9.80665,
  config~ : @spec.SolverConfig = @spec.SolverConfig::default(),
) -> World2D {
  {
    gx,
    gy,
    bodies: [],
    joints: [],
    joints_ext: [],
    config,
    accum: 0.0,
    events: [],
    sensors: [],
    prev_pairs: [],
  }
}

///|
/// Append `body` and return its index. Indices are stable until the world is
/// rebuilt.
pub fn World2D::add_body(self : World2D, b : Body2D) -> Int32 {
  let id = self.bodies.length()
  self.bodies.push(b)
  id
}

///|
/// Add a distance joint between bodies `a` and `b` with rest length `rest_len`.
pub fn World2D::add_distance_joint(
  self : World2D,
  a : Int32,
  b : Int32,
  rest_len : Double,
  stiffness~ : Double = 1.0,
) -> Unit {
  self.joints.push({ a, b, rest_len, stiffness, })
}

///|
/// Add an extended 2D mechanical joint (`Revolute`, `Prismatic`, `Weld`, `Rope`).
pub fn World2D::add_joint(self : World2D, j : Joint2D) -> Unit {
  self.joints_ext.push(j)
}

///|
fn has_pair(pairs : Array[(Int32, Int32)], p : (Int32, Int32)) -> Bool {
  for q in pairs {
    if q == p {
      return true
    }
  }
  false
}

///|
/// Advance the world by one fixed timestep `dt` using optional contact hooks.
pub fn World2D::step_with_hooks(
  self : World2D,
  dt : Double,
  filter~ : &@spec.ContactFilter = @spec.AllowAllFilter::new(),
  modifier~ : &@spec.ContactModify = @spec.NoopContactModify::new(),
) -> Unit {
  // 1. Velocity integration (respecting gravity_scale, damping, sleeping)
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic =>
        if !b.sleeping {
          b.vx += self.gx * b.gravity_scale * dt
          b.vy += self.gy * b.gravity_scale * dt
          if b.lin_damping > 0.0 {
            let f = clamp(1.0 - b.lin_damping * dt, 0.0, 1.0)
            b.vx *= f
            b.vy *= f
          }
          if b.ang_damping > 0.0 {
            b.omega *= clamp(1.0 - b.ang_damping * dt, 0.0, 1.0)
          }
        }
      _ => ()
    }
  }
  // 2. Broadphase via moonmath Bvh2
  let boxes : Array[@moonmath.Aabb2] = []
  for b in self.bodies {
    boxes.push(body_aabb2(b))
  }
  let bp = @spec.BvhBroadPhase2::new()
  let pairs = @spec.BroadPhase2::query_pairs(bp, boxes)
  let curr_pairs : Array[(Int32, Int32)] = []
  let contacts : Array[@spec.Contact2D] = []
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
    match collide_2d(i, j, a, b) {
      None => ()
      Some(raw) => {
        curr_pairs.push((i, j))
        let is_new = !has_pair(self.prev_pairs, (i, j))
        if a.is_sensor || b.is_sensor {
          if is_new {
            self.sensors.push(@spec.SensorEvent::Entered(i, j))
          }
          continue
        }
        match modifier.modify2(raw) {
          None => ()
          Some(c) => {
            if is_new {
              self.events.push(@spec.ContactEvent::Started(i, j))
            } else {
              self.events.push(@spec.ContactEvent::Ongoing(i, j))
            }
            contacts.push(c)
            solve_contact2(a, b, c, 0.8)
          }
        }
      }
    }
  }
  for p in self.prev_pairs {
    if !has_pair(curr_pairs, p) {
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
  // 3. Joints
  for jnt in self.joints {
    solve_distance_joint2(self.bodies, jnt)
  }
  for jnt in self.joints_ext {
    solve_joint2(self.bodies, jnt, dt)
  }
  // 4. Integrate positions & angles
  for b in self.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic =>
        if !b.sleeping {
          b.x += b.vx * dt
          b.y += b.vy * dt
          b.rot += b.omega * dt
        }
      @spec.BodyKind::Kinematic => {
        b.x += b.vx * dt
        b.y += b.vy * dt
        b.rot += b.omega * dt
      }
      @spec.BodyKind::Static => ()
    }
  }
  update_islands2(self.bodies, contacts, self.joints, self.config, dt)
}

///|
/// Advance the world by one fixed timestep `dt`.
pub fn World2D::step(self : World2D, dt : Double) -> Unit {
  self.step_with_hooks(dt)
}

///|
/// Accumulate variable `frame_dt`, run fixed `config.dt` steps, and return
/// the interpolation factor `alpha` in `[0, 1)`.
pub fn World2D::step_accumulated(self : World2D, frame_dt : Double) -> Double {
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
/// Deterministic FNV-1a state hash across every body's position, rotation, and velocity.
pub fn World2D::state_hash(self : World2D) -> UInt64 {
  let mut h : UInt64 = 14695981039346656037UL
  let prime : UInt64 = 1099511628211UL
  for b in self.bodies {
    let vals = [b.x, b.y, b.vx, b.vy, b.rot, b.omega]
    for v in vals {
      h = (h ^ v.reinterpret_as_uint64()) * prime
    }
  }
  h
}

///|
/// Snapshot of dynamic 2D body state for rollback/replay.
#derive(Eq, Debug)
pub(all) struct WorldSnapshot2D {
  states : Array[(Double, Double, Double, Double, Double, Double, Bool, Double)]
  accum : Double
}

///|
/// Capture a deterministic rollback snapshot of `self`.
pub fn World2D::snapshot(self : World2D) -> WorldSnapshot2D {
  let states = Array::makei(self.bodies.length(), fn(i) {
    let b = self.bodies[i]
    (b.x, b.y, b.vx, b.vy, b.rot, b.omega, b.sleeping, b.sleep_time)
  })
  { states, accum: self.accum, }
}

///|
/// Restore a previously captured rollback snapshot into `self`.
pub fn World2D::restore(self : World2D, snap : WorldSnapshot2D) -> Unit {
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
    b.vx = s.2
    b.vy = s.3
    b.rot = s.4
    b.omega = s.5
    b.sleeping = s.6
    b.sleep_time = s.7
  }
  self.accum = snap.accum
}
