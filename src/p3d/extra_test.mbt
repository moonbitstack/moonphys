///|
test "3d box-box, ccd, xpbd rope/cloth, character, vehicle, and rollback" {
  // Box3-Box3 narrow phase
  let b1 = @p3d.Body3D::static_body(
    0.0,
    0.0,
    0.0,
    @spec.Shape3D::Box3(2.0, 0.5, 2.0),
  )
  let b2 = @p3d.Body3D::dynamic(
    0.0,
    0.9,
    0.0,
    1.0,
    @spec.Shape3D::Box3(0.5, 0.5, 0.5),
  )
  assert_true(@p3d.collide_3d(0, 1, b1, b2) is Some(_))

  // Rotated Box3-Box3
  b2.qx = 0.0
  b2.qy = 0.3826834
  b2.qz = 0.0
  b2.qw = 0.9238795
  assert_true(@p3d.gjk3_intersect(b1, b2))
  assert_true(@p3d.collide_3d(0, 1, b1, b2) is Some(_))

  // 3D CCD
  match
    @p3d.toi_sphere_sphere(
      0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.5, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.2,
    ) {
    Some(t) => assert_true((t - 0.5).abs() < 1.0e-6)
    None => assert_true(false)
  }

  // XPBD rope substep-invariance check
  let r4 = @p3d.XpbdWorld::rope(5, 0.5, compliance=0.002)
  let r16 = @p3d.XpbdWorld::rope(5, 0.5, compliance=0.002)
  for _i = 0; _i < 20; _i = _i + 1 {
    r4.step(1.0 / 60.0, substeps=4)
    r16.step(1.0 / 60.0, substeps=16)
  }
  assert_true(r4.particles[4].y < 0.0)
  assert_true((r4.particles[4].y - r16.particles[4].y).abs() < 0.25)

  // XPBD cloth
  let cloth = @p3d.XpbdWorld::cloth(3, 3, 0.5)
  cloth.step(1.0 / 60.0, substeps=4)
  assert_eq(cloth.particles[0].y, 0.0)
  assert_true(cloth.particles[4].y < 0.0)

  // Character3D & Vehicle3D & snapshot/restore
  let w = @p3d.World3D::new(gx=0.0, gy=-10.0, gz=0.0)
  let _ = w.add_body(
    @p3d.Body3D::static_body(
      0.0,
      -0.5,
      0.0,
      @spec.Shape3D::Box3(20.0, 0.5, 20.0),
    ),
  )
  let hero = w.add_body(
    @p3d.Body3D::kinematic(0.0, 0.5, 0.0, @spec.Shape3D::Capsule3(0.3, 0.4)),
  )
  let ctrl = @p3d.Character3D::new(hero)
  ctrl.move_and_slide(w, 0.0, -0.5, 0.0)
  assert_true(ctrl.grounded)

  let car_body = w.add_body(
    @p3d.Body3D::dynamic(
      2.0,
      0.8,
      0.0,
      100.0,
      @spec.Shape3D::Box3(1.0, 0.3, 2.0),
    ),
  )
  let veh = @p3d.Vehicle3D::new(car_body)
  veh.add_wheel(-0.8, -0.2, 1.2)
  veh.add_wheel(0.8, -0.2, 1.2)
  veh.step(w, 1.0 / 60.0)
  assert_true(veh.wheels[0].grounded)
  assert_true(@p3d.tire_lateral_force(0.1, 1000.0, 0.8) != 0.0)

  let snap = w.snapshot()
  for _i = 0; _i < 15; _i = _i + 1 {
    w.step(1.0 / 60.0)
  }
  let h1 = w.state_hash()
  w.restore(snap)
  for _i = 0; _i < 15; _i = _i + 1 {
    w.step(1.0 / 60.0)
  }
  assert_eq(w.state_hash(), h1)
}
