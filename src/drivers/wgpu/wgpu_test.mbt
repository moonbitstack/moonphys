// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
test "xpbd wgpu wgsl emission and symplectic parity" {
  assert_true(@wgpu.compile_xpbd_wgpu(0, -9.8, 0.1) is Err(_))
  assert_true(@wgpu.compile_xpbd_wgpu(2, -9.8, -0.1) is Err(_))
  let pipe = match @wgpu.compile_xpbd_wgpu(3, -10.0, 0.5) {
    Ok(p) => p
    Err(msg) => fail("compile failed: \{msg}")
  }
  assert_eq(pipe.wgsl.length(), 2)
  assert_true(pipe.wgsl[0].contains("@compute"))
  assert_true(pipe.wgsl[1].contains("@compute"))

  let pos : Array[Double] = [10.0, 5.0, 0.0]
  let vel : Array[Double] = [0.0, 2.0, 0.0]
  let inv_m : Array[Double] = [1.0, 0.5, 0.0]
  let (p1, v1) = match
    @wgpu.step_xpbd_sim(pipe, pos[:], vel[:], inv_m[:], 0.5) {
    Ok(res) => res
    Err(msg) => fail("step failed: \{msg}")
  }
  // Body 0: v = 0 + (-10)*0.5 = -5.0, p = 10 + (-5)*0.5 = 7.5
  assert_eq(v1[0], -5.0)
  assert_eq(p1[0], 7.5)
  // Body 1: v = 2 + (-10)*0.5 = -3.0, p = 5 + (-3)*0.5 = 3.5
  assert_eq(v1[1], -3.0)
  assert_eq(p1[1], 3.5)
  // Body 2 (static, inv_mass == 0): stays fixed
  assert_eq(v1[2], 0.0)
  assert_eq(p1[2], 0.0)
}

///|
test "wgpu broadphase matches bvh broadphase in 2d and 3d" {
  let boxes2 = [
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(0.0, 0.0),
      @moonmath.Vec2::new(2.0, 2.0),
    ),
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(1.5, 1.5),
      @moonmath.Vec2::new(3.5, 3.5),
    ),
    @moonmath.Aabb2::new(
      @moonmath.Vec2::new(10.0, 10.0),
      @moonmath.Vec2::new(12.0, 12.0),
    ),
  ]
  let bvh2 : &@spec.BroadPhase2 = @spec.BvhBroadPhase2::new()
  let gpu2 : &@spec.BroadPhase2 = @wgpu.WgpuBroadPhase2::new()
  assert_eq(gpu2.query_pairs(boxes2), bvh2.query_pairs(boxes2))
  assert_eq(gpu2.query_pairs(boxes2), [(0, 1)])

  let boxes3 = [
    @moonmath.Aabb3::new(
      @moonmath.Vec3::new(0.0, 0.0, 0.0),
      @moonmath.Vec3::new(1.0, 1.0, 1.0),
    ),
    @moonmath.Aabb3::new(
      @moonmath.Vec3::new(0.5, 0.5, 0.5),
      @moonmath.Vec3::new(2.0, 2.0, 2.0),
    ),
    @moonmath.Aabb3::new(
      @moonmath.Vec3::new(5.0, 5.0, 5.0),
      @moonmath.Vec3::new(6.0, 6.0, 6.0),
    ),
  ]
  let bvh3 : &@spec.BroadPhase3 = @spec.BvhBroadPhase3::new()
  let gpu3 : &@spec.BroadPhase3 = @wgpu.WgpuBroadPhase3::new()
  assert_eq(gpu3.query_pairs(boxes3), bvh3.query_pairs(boxes3))
  assert_eq(gpu3.query_pairs(boxes3), [(0, 1)])
}
