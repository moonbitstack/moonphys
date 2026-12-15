///|
test "World3D::integrate_parallel and kinetic_energy_det match serial" {
  let make_world = () => {
    let w = @p3d.World3D::new(gx=0.25, gy=-9.8, gz=0.5)
    for i in 0..<24 {
      ignore(
        w.add_body(
          @p3d.Body3D::dynamic(
            i.to_double(),
            0.0,
            0.0,
            (i % 4 + 1).to_double(),
            @spec.Shape3D::Sphere(0.5),
          ),
        ),
      )
    }
    ignore(
      w.add_body(
        @p3d.Body3D::static_body(
          0.0,
          -10.0,
          0.0,
          @spec.Shape3D::Box3(10.0, 1.0, 10.0),
        ),
      ),
    )
    w
  }
  let w_seq = make_world()
  for b in w_seq.bodies {
    match b.kind {
      @spec.BodyKind::Dynamic => {
        b.vx += w_seq.gx * 0.016
        b.vy += w_seq.gy * 0.016
        b.vz += w_seq.gz * 0.016
        b.x += b.vx * 0.016
        b.y += b.vy * 0.016
        b.z += b.vz * 0.016
      }
      _ => ()
    }
  }
  let w_par = make_world()
  w_par.integrate_parallel(
    0.016,
    schedule=@par.ParSchedule::WorkStealing,
    grain=4,
  )
  for i in 0..<w_seq.bodies.length() {
    assert_eq(w_par.bodies[i], w_seq.bodies[i])
  }
  let e1 = w_par.kinetic_energy_det(workers=1)
  let e4 = w_par.kinetic_energy_det(workers=4)
  let e8 = w_par.kinetic_energy_det(workers=8)
  assert_eq(e1, e4)
  assert_eq(e4, e8)
  assert_true(e4 > 0.0)
}
