///|
test "World2D::integrate_parallel and kinetic_energy_det match serial" {
  let make_world = () => {
    let w = @p2d.World2D::new(gx=0.5, gy=-9.8)
    for i in 0..<24 {
      ignore(
        w.add_body(
          @p2d.Body2D::dynamic(
            i.to_double(),
            0.0,
            (i % 4 + 1).to_double(),
            @spec.Shape2D::Circle(0.5),
          ),
        ),
      )
    }
    ignore(
      w.add_body(
        @p2d.Body2D::static_body(0.0, -10.0, @spec.Shape2D::Box2(10.0, 1.0)),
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
        b.x += b.vx * 0.016
        b.y += b.vy * 0.016
      }
      _ => ()
    }
  }
  let h_seq = w_seq.state_hash()
  for
    sched in [
      @par.ParSchedule::Static,
      @par.ParSchedule::Guided,
      @par.ParSchedule::WorkStealing,
    ] {
    let w = make_world()
    w.integrate_parallel(0.016, schedule=sched, grain=4)
    assert_eq(w.state_hash(), h_seq)
    let e1 = w.kinetic_energy_det(workers=1)
    let e4 = w.kinetic_energy_det(workers=4)
    let e8 = w.kinetic_energy_det(workers=8)
    assert_eq(e1, e4)
    assert_eq(e4, e8)
    assert_true(e4 > 0.0)
  }
}
