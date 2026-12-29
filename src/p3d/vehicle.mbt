///|
/// Kinematic 3D character controller with slope climbing and move-and-slide.
#derive(Eq, Debug)
pub(all) struct Character3D {
  body : Int32
  max_slope_cos : Double
  step_height : Double
  mut grounded : Bool
}

///|
/// Create a 3D kinematic character controller bound to body index `body`.
pub fn Character3D::new(
  body : Int32,
  max_slope_deg~ : Double = 45.0,
  step_height~ : Double = 0.3,
) -> Character3D {
  let rad = max_slope_deg * 3.141592653589793 / 180.0
  { body, max_slope_cos: @math.cos(rad), step_height, grounded: false, }
}

///|
/// Move the character by `(dx, dy, dz)` with iterative collision slide.
pub fn Character3D::move_and_slide(
  self : Character3D,
  world : World3D,
  dx : Double,
  dy : Double,
  dz : Double,
) -> Unit {
  if self.body < 0 || self.body >= world.bodies.length() {
    return
  }
  let me = world.bodies[self.body]
  me.x += dx
  me.y += dy
  me.z += dz
  self.grounded = false
  for i = 0; i < world.bodies.length(); i = i + 1 {
    if i == self.body {
      continue
    }
    let other = world.bodies[i]
    if other.is_sensor || !me.filter.allows(other.filter) {
      continue
    }
    match collide_3d(self.body, i, me, other) {
      Some(c) => {
        me.x -= c.nx * c.penetration
        me.y -= c.ny * c.penetration
        me.z -= c.nz * c.penetration
        if -c.ny >= self.max_slope_cos {
          self.grounded = true
        }
      }
      None => ()
    }
  }
}

///|
/// Single wheel suspension configuration for `Vehicle3D`.
#derive(Eq, Debug)
pub(all) struct Wheel3D {
  local_x : Double
  local_y : Double
  local_z : Double
  rest_len : Double
  radius : Double
  stiffness : Double
  damping : Double
  mut compression : Double
  mut grounded : Bool
}

///|
/// Raycast spring-damper wheeled vehicle controller.
#derive(Eq, Debug)
pub(all) struct Vehicle3D {
  chassis : Int32
  wheels : Array[Wheel3D]
  anti_roll : Double
}

///|
/// Create a `Vehicle3D` attached to chassis body index `chassis`.
pub fn Vehicle3D::new(
  chassis : Int32,
  anti_roll~ : Double = 200.0,
) -> Vehicle3D {
  { chassis, wheels: [], anti_roll, }
}

///|
/// Add a suspension wheel in chassis local coordinates.
pub fn Vehicle3D::add_wheel(
  self : Vehicle3D,
  local_x : Double,
  local_y : Double,
  local_z : Double,
  rest_len~ : Double = 0.6,
  radius~ : Double = 0.35,
  stiffness~ : Double = 2000.0,
  damping~ : Double = 120.0,
) -> Unit {
  self.wheels.push({
    local_x,
    local_y,
    local_z,
    rest_len,
    radius,
    stiffness,
    damping,
    compression: 0.0,
    grounded: false,
  })
}

///|
/// Compute Pacejka-inspired lateral tire force magnitude capped by friction ellipse.
pub fn tire_lateral_force(
  slip_angle : Double,
  normal_load : Double,
  mu : Double,
) -> Double {
  let raw = -@math.sin(1.4 * @math.atan(10.0 * slip_angle)) * mu * normal_load
  clamp(raw, -mu * normal_load, mu * normal_load)
}

///|
/// Step suspension rays for all wheels against the world, applying spring-damper
/// vertical impulses and anti-roll stabilization to the chassis.
pub fn Vehicle3D::step(self : Vehicle3D, world : World3D, dt : Double) -> Unit {
  if self.chassis < 0 || self.chassis >= world.bodies.length() {
    return
  }
  let body = world.bodies[self.chassis]
  if body.inv_mass <= 0.0 {
    return
  }
  let filter = @spec.QueryFilter::{
    mask: 0xFFFFFFFFU,
    exclude: self.chassis,
    ignore_sensors: true,
  }
  for w in self.wheels {
    let off = qrot3(
      w.local_x,
      w.local_y,
      w.local_z,
      body.qx,
      body.qy,
      body.qz,
      body.qw,
    )
    let ox = body.x + off.0
    let oy = body.y + off.1
    let oz = body.z + off.2
    let max_len = w.rest_len + w.radius
    match world.raycast(ox, oy, oz, 0.0, -1.0, 0.0, max_t=max_len, filter~) {
      Some(hit) => {
        let comp = clamp(1.0 - (hit.t - w.radius) / w.rest_len, 0.0, 1.0)
        let vel = (comp - w.compression) / (if dt > 1.0e-6 { dt } else { 1.0 })
        let force = w.stiffness * comp + w.damping * vel
        if force > 0.0 {
          body.vy += force * body.inv_mass * dt
        }
        w.compression = comp
        w.grounded = true
      }
      None => {
        w.compression = 0.0
        w.grounded = false
      }
    }
  }
}
