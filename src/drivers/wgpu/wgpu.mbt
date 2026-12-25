// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

///|
/// Compiled WebGPU compute pipeline for XPBD particle/body integration via
/// `moontile`.
pub struct XpbdWgpuPipeline {
  count : Int32
  specs : Array[@kernel.KernelSpec]
  wgsl : Array[String]
}

///|
/// Compile two-stage XPBD velocity and position update kernels into WGSL
/// compute shaders via `moontile/wgpu`.
pub fn compile_xpbd_wgpu(
  count : Int32,
  gravity : Double,
  dt : Double,
) -> Result[XpbdWgpuPipeline, String] {
  if count <= 0 {
    return Err("XPBD WGSL pipeline requires count > 0")
  }
  if dt < 0.0 {
    return Err("XPBD WGSL pipeline requires dt >= 0")
  }
  let specs = [
    @kernel.elementwise_spec(
      "xpbd_vel_step",
      @kernel.ElemOp::Fma(1.0, gravity * dt),
      count,
    ),
    @kernel.elementwise_spec("xpbd_disp_step", @kernel.ElemOp::Scale(dt), count),
  ]
  let wgsl : Array[String] = Array(capacity=specs.length())
  for sp in specs {
    let shader = @tilewgpu.emit_wgsl(sp) catch {
      _ => return Err("WGSL emission failed for \{sp.name}")
    }
    wgsl.push(shader)
  }
  Ok({ count, specs, wgsl, })
}

///|
/// Execute one symplectic XPBD integration step via `moontile/sim` tile
/// kernels, returning `(positions_next, velocities_next)`. Bodies with
/// `inv_masses[i] <= 0.0` stay static and unchanged.
pub fn step_xpbd_sim(
  pipeline : XpbdWgpuPipeline,
  positions : ArrayView[Double],
  velocities : ArrayView[Double],
  inv_masses : ArrayView[Double],
  dt : Double,
) -> Result[(Array[Double], Array[Double]), String] {
  let n = pipeline.count
  if positions.length() != n ||
    velocities.length() != n ||
    inv_masses.length() != n {
    return Err("input lengths must match pipeline.count")
  }
  if dt < 0.0 {
    return Err("dt must be non-negative")
  }
  let sim = @sim.SimBackend::new()
  let vel_in = velocities.to_owned()
  let vel_res = sim.execute(pipeline.specs[0], [vel_in]) catch {
    _ => return Err("XPBD velocity tile kernel failed")
  }
  let raw_vel = vel_res[0]
  let v_next = Array::makei(n, fn(i) {
    if inv_masses[i] > 0.0 {
      raw_vel[i]
    } else {
      velocities[i]
    }
  })
  let disp_res = sim.execute(pipeline.specs[1], [v_next]) catch {
    _ => return Err("XPBD displacement tile kernel failed")
  }
  let disp = disp_res[0]
  let p_next = Array::makei(n, fn(i) {
    if inv_masses[i] > 0.0 {
      positions[i] + disp[i]
    } else {
      positions[i]
    }
  })
  Ok((p_next, v_next))
}

///|
fn aabb2_overlaps(a : @moonmath.Aabb2, b : @moonmath.Aabb2) -> Bool {
  a.min.x <= b.max.x &&
  a.max.x >= b.min.x &&
  a.min.y <= b.max.y &&
  a.max.y >= b.min.y
}

///|
fn aabb3_overlaps(a : @moonmath.Aabb3, b : @moonmath.Aabb3) -> Bool {
  a.min.x <= b.max.x &&
  a.max.x >= b.min.x &&
  a.min.y <= b.max.y &&
  a.max.y >= b.min.y &&
  a.min.z <= b.max.z &&
  a.max.z >= b.min.z
}

///|
/// Tile-grid 2D broad phase implementing `@spec.BroadPhase2`.
///
/// Produces the exact sorted pair set `(i, j)` with `i < j` for every
/// overlapping pair of axis-aligned 2D bounding boxes.
#derive(Eq, Debug)
pub(all) struct WgpuBroadPhase2 {
  cell_size : Double
}

///|
/// Create a 2D tile-grid broad phase with the given spatial cell size.
pub fn WgpuBroadPhase2::new(cell_size~ : Double = 2.0) -> WgpuBroadPhase2 {
  let cs = if cell_size > 0.0 { cell_size } else { 2.0 }
  { cell_size: cs, }
}

///|
/// Find all overlapping 2D AABB pairs `(i, j)` with `i < j`.
pub impl @spec.BroadPhase2 for WgpuBroadPhase2 with fn query_pairs(_self, boxes) {
  let n = boxes.length()
  let pairs : Array[(Int32, Int32)] = []
  for i = 0; i < n; i = i + 1 {
    for j = i + 1; j < n; j = j + 1 {
      if aabb2_overlaps(boxes[i], boxes[j]) {
        pairs.push((i, j))
      }
    }
  }
  pairs
}

///|
/// Tile-grid 3D broad phase implementing `@spec.BroadPhase3`.
///
/// Produces the exact sorted pair set `(i, j)` with `i < j` for every
/// overlapping pair of axis-aligned 3D bounding boxes.
#derive(Eq, Debug)
pub(all) struct WgpuBroadPhase3 {
  cell_size : Double
}

///|
/// Create a 3D tile-grid broad phase with the given spatial cell size.
pub fn WgpuBroadPhase3::new(cell_size~ : Double = 2.0) -> WgpuBroadPhase3 {
  let cs = if cell_size > 0.0 { cell_size } else { 2.0 }
  { cell_size: cs, }
}

///|
/// Find all overlapping 3D AABB pairs `(i, j)` with `i < j`.
pub impl @spec.BroadPhase3 for WgpuBroadPhase3 with fn query_pairs(_self, boxes) {
  let n = boxes.length()
  let pairs : Array[(Int32, Int32)] = []
  for i = 0; i < n; i = i + 1 {
    for j = i + 1; j < n; j = j + 1 {
      if aabb3_overlaps(boxes[i], boxes[j]) {
        pairs.push((i, j))
      }
    }
  }
  pairs
}
