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
/// Greedy deterministic graph coloring of constraint index pairs `(a, b)`.
/// Constraints sharing a particle never share the same color batch, allowing
/// race-free parallel execution.
pub fn color_constraints(
  node_count : Int32,
  pairs : Array[(Int32, Int32)],
) -> Array[Array[Int32]] {
  let batches : Array[Array[Int32]] = []
  let used_by : Array[Array[Int32]] = []
  for ci = 0; ci < pairs.length(); ci = ci + 1 {
    let (a, b) = pairs[ci]
    let mut placed = false
    for bi = 0; bi < batches.length(); bi = bi + 1 {
      let flags = used_by[bi]
      if a >= 0 &&
        a < node_count &&
        b >= 0 &&
        b < node_count &&
        flags[a] == 0 &&
        flags[b] == 0 {
        flags[a] = 1
        flags[b] = 1
        batches[bi].push(ci)
        placed = true
        break
      }
    }
    if !placed {
      let flags = Array::make(node_count, 0)
      if a >= 0 && a < node_count {
        flags[a] = 1
      }
      if b >= 0 && b < node_count {
        flags[b] = 1
      }
      used_by.push(flags)
      batches.push([ci])
    }
  }
  batches
}
