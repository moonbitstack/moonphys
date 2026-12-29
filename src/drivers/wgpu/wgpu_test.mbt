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
  assert_eq(v1[0], -5.0)
  assert_eq(p1[0], 7.5)
  assert_eq(v1[1], -3.0)
  assert_eq(p1[1], 3.5)
  assert_eq(v1[2], 0.0)
  assert_eq(p1[2], 0.0)
}

///|
test "wgpu spatial-hash broadphase matches bvh on small and large scenes" {
  let boxes2 : Array[@moonmath.Aabb2] = []
  let boxes3 : Array[@moonmath.Aabb3] = []
  for i = 0; i < 40; i = i + 1 {
    let x = Float::from_double((i % 8).to_double() * 0.8)
    let y = Float::from_double((i / 8).to_double() * 0.8)
    boxes2.push(
      @moonmath.Aabb2::new(
        @moonmath.Vec2::new(x, y),
        @moonmath.Vec2::new(x + 1.0, y + 1.0),
      ),
    )
    boxes3.push(
      @moonmath.Aabb3::new(
        @moonmath.Vec3::new(x, y, 0.0),
        @moonmath.Vec3::new(x + 1.0, y + 1.0, 1.0),
      ),
    )
  }
  let bvh2 : &@spec.BroadPhase2 = @spec.BvhBroadPhase2::new()
  let gpu2 : &@spec.BroadPhase2 = @wgpu.WgpuBroadPhase2::new(cell_size=1.5)
  assert_eq(gpu2.query_pairs(boxes2), bvh2.query_pairs(boxes2))

  let bvh3 : &@spec.BroadPhase3 = @spec.BvhBroadPhase3::new()
  let gpu3 : &@spec.BroadPhase3 = @wgpu.WgpuBroadPhase3::new(cell_size=1.5)
  assert_eq(gpu3.query_pairs(boxes3), bvh3.query_pairs(boxes3))
}

///|
test "graph coloring isolates shared constraint vertices" {
  let pairs = [(0, 1), (1, 2), (2, 3), (3, 0)]
  let batches = @wgpu.color_constraints(4, pairs)
  assert_eq(batches.length(), 2)
  for batch in batches {
    let seen = Array::make(4, false)
    for idx in batch {
      let (a, b) = pairs[idx]
      assert_false(seen[a])
      assert_false(seen[b])
      seen[a] = true
      seen[b] = true
    }
  }
}
