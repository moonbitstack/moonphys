///|
/// A soft distance joint between bodies `a` and `b`.
///
/// Each step moves the pair toward `rest_len` proportionally to `stiffness`;
/// the correction is split by inverse mass so static anchors stay fixed.
#derive(Eq, Debug)
pub(all) struct DistanceJoint2D {
  a : Int32
  b : Int32
  rest_len : Double
  stiffness : Double
}

///|
/// 2D mechanical joint family supporting soft TGS parameters and limits.
#derive(Eq, Debug)
pub(all) enum Joint2D {
  Revolute(
    a~ : Int32,
    b~ : Int32,
    ax~ : Double,
    ay~ : Double,
    bx~ : Double,
    by~ : Double,
    min_angle~ : Double,
    max_angle~ : Double,
    has_limit~ : Bool,
    motor_speed~ : Double,
    max_torque~ : Double,
  )
  Prismatic(
    a~ : Int32,
    b~ : Int32,
    axis_x~ : Double,
    axis_y~ : Double,
    min_trans~ : Double,
    max_trans~ : Double,
    has_limit~ : Bool,
  )
  Weld(
    a~ : Int32,
    b~ : Int32,
    rest_rot~ : Double,
    hertz~ : Double,
    zeta~ : Double,
  )
  Rope(a~ : Int32, b~ : Int32, max_len~ : Double)
}

///|
fn solve_distance_joint2(bodies : Array[Body2D], jnt : DistanceJoint2D) -> Unit {
  let a = bodies[jnt.a]
  let b = bodies[jnt.b]
  let inv_sum = a.inv_mass + b.inv_mass
  if inv_sum <= 0.0 {
    return
  }
  let dx = b.x - a.x
  let dy = b.y - a.y
  let dist = (dx * dx + dy * dy).sqrt()
  if dist > 1.0e-12 {
    let err = (dist - jnt.rest_len) * jnt.stiffness / inv_sum
    let nx = dx / dist
    let ny = dy / dist
    a.x += err * a.inv_mass * nx
    a.y += err * a.inv_mass * ny
    b.x -= err * b.inv_mass * nx
    b.y -= err * b.inv_mass * ny
  }
}

///|
fn solve_joint2(bodies : Array[Body2D], jnt : Joint2D, dt : Double) -> Unit {
  match jnt {
    Revolute(
      a~,
      b~,
      ax~,
      ay~,
      bx~,
      by~,
      min_angle~,
      max_angle~,
      has_limit~,
      motor_speed~,
      max_torque~,
    ) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum <= 0.0 {
        return
      }
      let (rax, ray) = rot2(ax, ay, ba.rot)
      let (rbx, rby) = rot2(bx, by, bb.rot)
      let cx = bb.x + rbx - (ba.x + rax)
      let cy = bb.y + rby - (ba.y + ray)
      ba.x += cx * ba.inv_mass / inv_sum
      ba.y += cy * ba.inv_mass / inv_sum
      bb.x -= cx * bb.inv_mass / inv_sum
      bb.y -= cy * bb.inv_mass / inv_sum
      let inv_i = ba.inv_inertia + bb.inv_inertia
      if inv_i > 0.0 {
        if has_limit {
          let ang = bb.rot - ba.rot
          if ang < min_angle {
            let err = min_angle - ang
            ba.rot -= err * ba.inv_inertia / inv_i
            bb.rot += err * bb.inv_inertia / inv_i
          } else if ang > max_angle {
            let err = max_angle - ang
            ba.rot -= err * ba.inv_inertia / inv_i
            bb.rot += err * bb.inv_inertia / inv_i
          }
        }
        if max_torque > 0.0 && dt > 0.0 {
          let rel_w = bb.omega - ba.omega
          let j = clamp(
            (motor_speed - rel_w) / inv_i,
            -max_torque * dt,
            max_torque * dt,
          )
          ba.omega -= j * ba.inv_inertia
          bb.omega += j * bb.inv_inertia
        }
      }
    }
    Prismatic(a~, b~, axis_x~, axis_y~, min_trans~, max_trans~, has_limit~) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum <= 0.0 {
        return
      }
      let l = (axis_x * axis_x + axis_y * axis_y).sqrt()
      if l <= 1.0e-12 {
        return
      }
      let ux = axis_x / l
      let uy = axis_y / l
      let px = -uy
      let py = ux
      let dx = bb.x - ba.x
      let dy = bb.y - ba.y
      let perp = dx * px + dy * py
      ba.x += perp * px * ba.inv_mass / inv_sum
      ba.y += perp * py * ba.inv_mass / inv_sum
      bb.x -= perp * px * bb.inv_mass / inv_sum
      bb.y -= perp * py * bb.inv_mass / inv_sum
      if has_limit {
        let proj = dx * ux + dy * uy
        if proj < min_trans {
          let err = min_trans - proj
          ba.x -= err * ux * ba.inv_mass / inv_sum
          ba.y -= err * uy * ba.inv_mass / inv_sum
          bb.x += err * ux * bb.inv_mass / inv_sum
          bb.y += err * uy * bb.inv_mass / inv_sum
        } else if proj > max_trans {
          let err = max_trans - proj
          ba.x -= err * ux * ba.inv_mass / inv_sum
          ba.y -= err * uy * ba.inv_mass / inv_sum
          bb.x += err * ux * bb.inv_mass / inv_sum
          bb.y += err * uy * bb.inv_mass / inv_sum
        }
      }
    }
    Weld(a~, b~, rest_rot~, hertz~, zeta~) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum > 0.0 {
        let (ms, _, _) = @spec.soft_constraint(hertz, zeta, dt)
        let dx = (bb.x - ba.x) * ms
        let dy = (bb.y - ba.y) * ms
        ba.x += dx * ba.inv_mass / inv_sum
        ba.y += dy * ba.inv_mass / inv_sum
        bb.x -= dx * bb.inv_mass / inv_sum
        bb.y -= dy * bb.inv_mass / inv_sum
      }
      let inv_i = ba.inv_inertia + bb.inv_inertia
      if inv_i > 0.0 {
        let err = bb.rot - ba.rot - rest_rot
        ba.rot += err * ba.inv_inertia / inv_i
        bb.rot -= err * bb.inv_inertia / inv_i
      }
    }
    Rope(a~, b~, max_len~) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum <= 0.0 {
        return
      }
      let dx = bb.x - ba.x
      let dy = bb.y - ba.y
      let dist = (dx * dx + dy * dy).sqrt()
      if dist > max_len && dist > 1.0e-12 {
        let err = (dist - max_len) / inv_sum
        let nx = dx / dist
        let ny = dy / dist
        ba.x += err * ba.inv_mass * nx
        ba.y += err * ba.inv_mass * ny
        bb.x -= err * bb.inv_mass * nx
        bb.y -= err * bb.inv_mass * ny
      }
    }
  }
}
