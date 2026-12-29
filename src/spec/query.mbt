///|
/// Broad-phase pair query for 2D axis-aligned bounding boxes.
///
/// Implement this trait to plug a custom broad phase into the 2D pipeline.
pub(open) trait BroadPhase2 {
  fn query_pairs(Self, Array[@moonmath.Aabb2]) -> Array[(Int32, Int32)]
}

///|
/// Broad-phase pair query for 3D axis-aligned bounding boxes.
///
/// Implement this trait to plug a custom broad phase into the 3D pipeline.
pub(open) trait BroadPhase3 {
  fn query_pairs(Self, Array[@moonmath.Aabb3]) -> Array[(Int32, Int32)]
}

///|
/// 2D broad phase backed by `@moonmath/spatial`'s bounding volume hierarchy.
#derive(Eq, Debug)
pub(all) struct BvhBroadPhase2 {
  unit_tag : Int32
}

///|
/// Create an empty `BvhBroadPhase2` marker.
pub fn BvhBroadPhase2::new() -> BvhBroadPhase2 {
  { unit_tag: 0, }
}

///|
/// Build a `Bvh2` over the boxes and report every overlapping pair `(i, j)`
/// with `i < j`.
pub impl BroadPhase2 for BvhBroadPhase2 with fn query_pairs(_self, boxes) {
  let items : Array[(@moonmath.Aabb2, Int32)] = []
  for i = 0; i < boxes.length(); i = i + 1 {
    items.push((boxes[i], i))
  }
  let bvh = @spatial.Bvh2::build(items)
  let pairs : Array[(Int32, Int32)] = []
  for i = 0; i < boxes.length(); i = i + 1 {
    let hits = bvh.query_aabb(boxes[i])
    for j in hits {
      if i < j {
        pairs.push((i, j))
      }
    }
  }
  pairs.sort()
  pairs
}

///|
/// 3D broad phase backed by `@moonmath/spatial`'s bounding volume hierarchy.
#derive(Eq, Debug)
pub(all) struct BvhBroadPhase3 {
  unit_tag : Int32
}

///|
/// Create an empty `BvhBroadPhase3` marker.
pub fn BvhBroadPhase3::new() -> BvhBroadPhase3 {
  { unit_tag: 0, }
}

///|
/// Build a `Bvh3` over the boxes and report every overlapping pair `(i, j)`
/// with `i < j`.
pub impl BroadPhase3 for BvhBroadPhase3 with fn query_pairs(_self, boxes) {
  let items : Array[(@moonmath.Aabb3, Int32)] = []
  for i = 0; i < boxes.length(); i = i + 1 {
    items.push((boxes[i], i))
  }
  let bvh = @spatial.Bvh3::build(items)
  let pairs : Array[(Int32, Int32)] = []
  for i = 0; i < boxes.length(); i = i + 1 {
    let hits = bvh.query_aabb(boxes[i])
    for j in hits {
      if i < j {
        pairs.push((i, j))
      }
    }
  }
  pairs.sort()
  pairs
}

///|
fn aabb2_hit(a : @moonmath.Aabb2, b : @moonmath.Aabb2) -> Bool {
  a.min.x <= b.max.x &&
  a.max.x >= b.min.x &&
  a.min.y <= b.max.y &&
  a.max.y >= b.min.y
}

///|
fn aabb3_hit(a : @moonmath.Aabb3, b : @moonmath.Aabb3) -> Bool {
  a.min.x <= b.max.x &&
  a.max.x >= b.min.x &&
  a.min.y <= b.max.y &&
  a.max.y >= b.min.y &&
  a.min.z <= b.max.z &&
  a.max.z >= b.min.z
}

///|
fn fat2(b : @moonmath.Aabb2, margin : Float) -> @moonmath.Aabb2 {
  @moonmath.Aabb2::new(
    @moonmath.Vec2::new(b.min.x - margin, b.min.y - margin),
    @moonmath.Vec2::new(b.max.x + margin, b.max.y + margin),
  )
}

///|
fn fat3(b : @moonmath.Aabb3, margin : Float) -> @moonmath.Aabb3 {
  @moonmath.Aabb3::new(
    @moonmath.Vec3::new(b.min.x - margin, b.min.y - margin, b.min.z - margin),
    @moonmath.Vec3::new(b.max.x + margin, b.max.y + margin, b.max.z + margin),
  )
}

///|
fn contains2(outer : @moonmath.Aabb2, inner : @moonmath.Aabb2) -> Bool {
  outer.min.x <= inner.min.x &&
  outer.min.y <= inner.min.y &&
  outer.max.x >= inner.max.x &&
  outer.max.y >= inner.max.y
}

///|
fn contains3(outer : @moonmath.Aabb3, inner : @moonmath.Aabb3) -> Bool {
  outer.min.x <= inner.min.x &&
  outer.min.y <= inner.min.y &&
  outer.min.z <= inner.min.z &&
  outer.max.x >= inner.max.x &&
  outer.max.y >= inner.max.y &&
  outer.max.z >= inner.max.z
}

///|
/// Incremental fat-AABB broad-phase cache for 2D scenes.
pub(all) struct DynamicTree2 {
  margin : Float
  tight : Array[@moonmath.Aabb2]
  fats : Array[@moonmath.Aabb2]
  alive : Array[Bool]
  mut dirty : Bool
}

///|
/// Create a 2D incremental fat-AABB tree with the given expansion `margin`.
pub fn DynamicTree2::new(margin~ : Float = 0.1) -> DynamicTree2 {
  { margin, tight: [], fats: [], alive: [], dirty: false, }
}

///|
/// Insert a tight AABB and return its proxy ID.
pub fn DynamicTree2::insert(
  self : DynamicTree2,
  box : @moonmath.Aabb2,
) -> Int32 {
  let id = self.tight.length()
  self.tight.push(box)
  self.fats.push(fat2(box, self.margin))
  self.alive.push(true)
  self.dirty = true
  id
}

///|
/// Update a proxy's tight AABB. Returns `true` if its fat box had to expand.
pub fn DynamicTree2::update(
  self : DynamicTree2,
  id : Int32,
  box : @moonmath.Aabb2,
) -> Bool {
  if id < 0 || id >= self.tight.length() || !self.alive[id] {
    return false
  }
  self.tight[id] = box
  if contains2(self.fats[id], box) {
    return false
  }
  self.fats[id] = fat2(box, self.margin)
  self.dirty = true
  true
}

///|
/// Remove a proxy from the tree.
pub fn DynamicTree2::remove(self : DynamicTree2, id : Int32) -> Unit {
  if id >= 0 && id < self.alive.length() {
    self.alive[id] = false
    self.dirty = true
  }
}

///|
/// Query all alive proxy IDs overlapping `area`.
pub fn DynamicTree2::query_aabb(
  self : DynamicTree2,
  area : @moonmath.Aabb2,
) -> Array[Int32] {
  let out : Array[Int32] = []
  for i = 0; i < self.tight.length(); i = i + 1 {
    if self.alive[i] && aabb2_hit(self.tight[i], area) {
      out.push(i)
    }
  }
  out
}

///|
/// Report all overlapping alive proxy pairs `(i, j)` with `i < j`.
pub fn DynamicTree2::pairs(self : DynamicTree2) -> Array[(Int32, Int32)] {
  let items : Array[(@moonmath.Aabb2, Int32)] = []
  for i = 0; i < self.tight.length(); i = i + 1 {
    if self.alive[i] {
      items.push((self.tight[i], i))
    }
  }
  let bvh = @spatial.Bvh2::build(items)
  let out : Array[(Int32, Int32)] = []
  for item in items {
    let (box, i) = item
    for j in bvh.query_aabb(box) {
      if i < j {
        out.push((i, j))
      }
    }
  }
  out.sort()
  self.dirty = false
  out
}

///|
pub impl BroadPhase2 for DynamicTree2 with fn query_pairs(_self, boxes) {
  let bp = BvhBroadPhase2::new()
  BroadPhase2::query_pairs(bp, boxes)
}

///|
/// Incremental fat-AABB broad-phase cache for 3D scenes.
pub(all) struct DynamicTree3 {
  margin : Float
  tight : Array[@moonmath.Aabb3]
  fats : Array[@moonmath.Aabb3]
  alive : Array[Bool]
  mut dirty : Bool
}

///|
/// Create a 3D incremental fat-AABB tree with the given expansion `margin`.
pub fn DynamicTree3::new(margin~ : Float = 0.1) -> DynamicTree3 {
  { margin, tight: [], fats: [], alive: [], dirty: false, }
}

///|
/// Insert a tight AABB and return its proxy ID.
pub fn DynamicTree3::insert(
  self : DynamicTree3,
  box : @moonmath.Aabb3,
) -> Int32 {
  let id = self.tight.length()
  self.tight.push(box)
  self.fats.push(fat3(box, self.margin))
  self.alive.push(true)
  self.dirty = true
  id
}

///|
/// Update a proxy's tight AABB. Returns `true` if its fat box had to expand.
pub fn DynamicTree3::update(
  self : DynamicTree3,
  id : Int32,
  box : @moonmath.Aabb3,
) -> Bool {
  if id < 0 || id >= self.tight.length() || !self.alive[id] {
    return false
  }
  self.tight[id] = box
  if contains3(self.fats[id], box) {
    return false
  }
  self.fats[id] = fat3(box, self.margin)
  self.dirty = true
  true
}

///|
/// Remove a proxy from the tree.
pub fn DynamicTree3::remove(self : DynamicTree3, id : Int32) -> Unit {
  if id >= 0 && id < self.alive.length() {
    self.alive[id] = false
    self.dirty = true
  }
}

///|
/// Query all alive proxy IDs overlapping `area`.
pub fn DynamicTree3::query_aabb(
  self : DynamicTree3,
  area : @moonmath.Aabb3,
) -> Array[Int32] {
  let out : Array[Int32] = []
  for i = 0; i < self.tight.length(); i = i + 1 {
    if self.alive[i] && aabb3_hit(self.tight[i], area) {
      out.push(i)
    }
  }
  out
}

///|
/// Report all overlapping alive proxy pairs `(i, j)` with `i < j`.
pub fn DynamicTree3::pairs(self : DynamicTree3) -> Array[(Int32, Int32)] {
  let items : Array[(@moonmath.Aabb3, Int32)] = []
  for i = 0; i < self.tight.length(); i = i + 1 {
    if self.alive[i] {
      items.push((self.tight[i], i))
    }
  }
  let bvh = @spatial.Bvh3::build(items)
  let out : Array[(Int32, Int32)] = []
  for item in items {
    let (box, i) = item
    for j in bvh.query_aabb(box) {
      if i < j {
        out.push((i, j))
      }
    }
  }
  out.sort()
  self.dirty = false
  out
}

///|
pub impl BroadPhase3 for DynamicTree3 with fn query_pairs(_self, boxes) {
  let bp = BvhBroadPhase3::new()
  BroadPhase3::query_pairs(bp, boxes)
}

///|
/// Ray hit result in 2D space.
#derive(Eq, Debug)
pub(all) struct RayHit2 {
  body : Int32
  t : Double
  x : Double
  y : Double
  nx : Double
  ny : Double
}

///|
/// Ray hit result in 3D space.
#derive(Eq, Debug)
pub(all) struct RayHit3 {
  body : Int32
  t : Double
  x : Double
  y : Double
  z : Double
  nx : Double
  ny : Double
  nz : Double
}

///|
/// Swept shape cast hit result in 2D space.
#derive(Eq, Debug)
pub(all) struct SweepHit2 {
  body : Int32
  toi : Double
  nx : Double
  ny : Double
}

///|
/// Swept shape cast hit result in 3D space.
#derive(Eq, Debug)
pub(all) struct SweepHit3 {
  body : Int32
  toi : Double
  nx : Double
  ny : Double
  nz : Double
}

///|
/// Filter applied to spatial queries (`raycast`, `shapecast`, `overlap`).
#derive(Eq, Debug)
pub(all) struct QueryFilter {
  mask : UInt32
  exclude : Int32
  ignore_sensors : Bool
}

///|
/// Default query filter accepting all layers and ignoring no body.
pub fn QueryFilter::all() -> QueryFilter {
  { mask: 0xFFFFFFFFU, exclude: -1, ignore_sensors: false, }
}
