///|
/// 3D mechanical joint family with soft TGS parameters.
#derive(Eq, Debug)
pub(all) enum Joint3D {
  Distance(a~ : Int32, b~ : Int32, rest_len~ : Double, stiffness~ : Double)
  Spherical(
    a~ : Int32,
    b~ : Int32,
    ax~ : Double,
    ay~ : Double,
    az~ : Double,
    bx~ : Double,
    by~ : Double,
    bz~ : Double,
  )
  Weld(a~ : Int32, b~ : Int32, hertz~ : Double, zeta~ : Double)
  Rope(a~ : Int32, b~ : Int32, max_len~ : Double)
}

///|
fn solve_joint3(bodies : Array[Body3D], jnt : Joint3D, dt : Double) -> Unit {
  match jnt {
    Distance(a~, b~, rest_len~, stiffness~) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum <= 0.0 {
        return
      }
      let dx = bb.x - ba.x
      let dy = bb.y - ba.y
      let dz = bb.z - ba.z
      let dist = (dx * dx + dy * dy + dz * dz).sqrt()
      if dist > 1.0e-12 {
        let err = (dist - rest_len) * stiffness / inv_sum
        let nx = dx / dist
        let ny = dy / dist
        let nz = dz / dist
        ba.x += err * ba.inv_mass * nx
        ba.y += err * ba.inv_mass * ny
        ba.z += err * ba.inv_mass * nz
        bb.x -= err * bb.inv_mass * nx
        bb.y -= err * bb.inv_mass * ny
        bb.z -= err * bb.inv_mass * nz
      }
    }
    Spherical(a~, b~, ax~, ay~, az~, bx~, by~, bz~) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum <= 0.0 {
        return
      }
      let ra = qrot3(ax, ay, az, ba.qx, ba.qy, ba.qz, ba.qw)
      let rb = qrot3(bx, by, bz, bb.qx, bb.qy, bb.qz, bb.qw)
      let cx = bb.x + rb.0 - (ba.x + ra.0)
      let cy = bb.y + rb.1 - (ba.y + ra.1)
      let cz = bb.z + rb.2 - (ba.z + ra.2)
      ba.x += cx * ba.inv_mass / inv_sum
      ba.y += cy * ba.inv_mass / inv_sum
      ba.z += cz * ba.inv_mass / inv_sum
      bb.x -= cx * bb.inv_mass / inv_sum
      bb.y -= cy * bb.inv_mass / inv_sum
      bb.z -= cz * bb.inv_mass / inv_sum
    }
    Weld(a~, b~, hertz~, zeta~) => {
      let ba = bodies[a]
      let bb = bodies[b]
      let inv_sum = ba.inv_mass + bb.inv_mass
      if inv_sum > 0.0 {
        let (ms, _, _) = @spec.soft_constraint(hertz, zeta, dt)
        let dx = (bb.x - ba.x) * ms
        let dy = (bb.y - ba.y) * ms
        let dz = (bb.z - ba.z) * ms
        ba.x += dx * ba.inv_mass / inv_sum
        ba.y += dy * ba.inv_mass / inv_sum
        ba.z += dz * ba.inv_mass / inv_sum
        bb.x -= dx * bb.inv_mass / inv_sum
        bb.y -= dy * bb.inv_mass / inv_sum
        bb.z -= dz * bb.inv_mass / inv_sum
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
      let dz = bb.z - ba.z
      let dist = (dx * dx + dy * dy + dz * dz).sqrt()
      if dist > max_len && dist > 1.0e-12 {
        let err = (dist - max_len) / inv_sum
        let nx = dx / dist
        let ny = dy / dist
        let nz = dz / dist
        ba.x += err * ba.inv_mass * nx
        ba.y += err * ba.inv_mass * ny
        ba.z += err * ba.inv_mass * nz
        bb.x -= err * bb.inv_mass * nx
        bb.y -= err * bb.inv_mass * ny
        bb.z -= err * bb.inv_mass * nz
      }
    }
  }
}
