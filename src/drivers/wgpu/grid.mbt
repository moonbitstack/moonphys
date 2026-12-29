// Copyright 2026 Leo Cheng
// SPDX-License-Identifier: Apache-2.0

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
fn cell_coord(v : Float, inv_cell : Double) -> Int32 {
  (v.to_double() * inv_cell).floor().to_int()
}

///|
fn hash_cell2(cx : Int32, cy : Int32) -> Int32 {
  let h = (cx * 73856093) ^ (cy * 19349663)
  let m = h & 0x7FFFFFFF
  m % 1024
}

///|
fn hash_cell3(cx : Int32, cy : Int32, cz : Int32) -> Int32 {
  let h = (cx * 73856093) ^ (cy * 19349663) ^ (cz * 83492791)
  let m = h & 0x7FFFFFFF
  m % 1024
}

///|
fn dedup_pairs(pairs : Array[(Int32, Int32)]) -> Array[(Int32, Int32)] {
  pairs.sort()
  let out : Array[(Int32, Int32)] = []
  for p in pairs {
    if out.length() == 0 || out[out.length() - 1] != p {
      out.push(p)
    }
  }
  out
}

///|
/// Spatial-hash tile-grid 2D broad phase implementing `@spec.BroadPhase2`.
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
/// Find all overlapping 2D AABB pairs `(i, j)` with `i < j` using cell bucketing.
pub impl @spec.BroadPhase2 for WgpuBroadPhase2 with fn query_pairs(self, boxes) {
  let n = boxes.length()
  if n <= 16 {
    let pairs : Array[(Int32, Int32)] = []
    for i = 0; i < n; i = i + 1 {
      for j = i + 1; j < n; j = j + 1 {
        if aabb2_overlaps(boxes[i], boxes[j]) {
          pairs.push((i, j))
        }
      }
    }
    return pairs
  }
  let inv = 1.0 / self.cell_size
  let buckets : Array[Array[Int32]] = Array::makei(1024, fn(_) { [] })
  let raw : Array[(Int32, Int32)] = []
  for i = 0; i < n; i = i + 1 {
    let b = boxes[i]
    let x0 = cell_coord(b.min.x, inv)
    let x1 = cell_coord(b.max.x, inv)
    let y0 = cell_coord(b.min.y, inv)
    let y1 = cell_coord(b.max.y, inv)
    if x1 - x0 <= 4 && y1 - y0 <= 4 {
      for cx = x0; cx <= x1; cx = cx + 1 {
        for cy = y0; cy <= y1; cy = cy + 1 {
          buckets[hash_cell2(cx, cy)].push(i)
        }
      }
    } else {
      for j = 0; j < n; j = j + 1 {
        if i != j && aabb2_overlaps(b, boxes[j]) {
          raw.push(if i < j { (i, j) } else { (j, i) })
        }
      }
    }
  }
  for bucket in buckets {
    let m = bucket.length()
    for a = 0; a < m; a = a + 1 {
      let i = bucket[a]
      for b = a + 1; b < m; b = b + 1 {
        let j = bucket[b]
        if i != j && aabb2_overlaps(boxes[i], boxes[j]) {
          raw.push(if i < j { (i, j) } else { (j, i) })
        }
      }
    }
  }
  dedup_pairs(raw)
}

///|
/// Spatial-hash tile-grid 3D broad phase implementing `@spec.BroadPhase3`.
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
/// Find all overlapping 3D AABB pairs `(i, j)` with `i < j` using cell bucketing.
pub impl @spec.BroadPhase3 for WgpuBroadPhase3 with fn query_pairs(self, boxes) {
  let n = boxes.length()
  if n <= 16 {
    let pairs : Array[(Int32, Int32)] = []
    for i = 0; i < n; i = i + 1 {
      for j = i + 1; j < n; j = j + 1 {
        if aabb3_overlaps(boxes[i], boxes[j]) {
          pairs.push((i, j))
        }
      }
    }
    return pairs
  }
  let inv = 1.0 / self.cell_size
  let buckets : Array[Array[Int32]] = Array::makei(1024, fn(_) { [] })
  let raw : Array[(Int32, Int32)] = []
  for i = 0; i < n; i = i + 1 {
    let b = boxes[i]
    let x0 = cell_coord(b.min.x, inv)
    let x1 = cell_coord(b.max.x, inv)
    let y0 = cell_coord(b.min.y, inv)
    let y1 = cell_coord(b.max.y, inv)
    let z0 = cell_coord(b.min.z, inv)
    let z1 = cell_coord(b.max.z, inv)
    if x1 - x0 <= 2 && y1 - y0 <= 2 && z1 - z0 <= 2 {
      for cx = x0; cx <= x1; cx = cx + 1 {
        for cy = y0; cy <= y1; cy = cy + 1 {
          for cz = z0; cz <= z1; cz = cz + 1 {
            buckets[hash_cell3(cx, cy, cz)].push(i)
          }
        }
      }
    } else {
      for j = 0; j < n; j = j + 1 {
        if i != j && aabb3_overlaps(b, boxes[j]) {
          raw.push(if i < j { (i, j) } else { (j, i) })
        }
      }
    }
  }
  for bucket in buckets {
    let m = bucket.length()
    for a = 0; a < m; a = a + 1 {
      let i = bucket[a]
      for b = a + 1; b < m; b = b + 1 {
        let j = bucket[b]
        if i != j && aabb3_overlaps(boxes[i], boxes[j]) {
          raw.push(if i < j { (i, j) } else { (j, i) })
        }
      }
    }
  }
  dedup_pairs(raw)
}
