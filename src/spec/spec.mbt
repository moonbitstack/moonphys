///|
/// How a body is moved by the solver.
///
/// `Static` bodies never move and have infinite mass. `Dynamic` bodies are
/// integrated with gravity, impulse response and positional correction.
/// `Kinematic` bodies keep their velocity but are not pushed by gravity.
#derive(Eq, Debug)
pub(all) enum BodyKind {
  Static
  Dynamic
  Kinematic
}

///|
/// Surface response of a colliding pair.
///
/// The solver combines two bodies by taking the larger restitution and the
/// configured friction for the contact.
#derive(Eq, Debug)
pub(all) struct Material {
  restitution : Double
  friction : Double
}

///|
/// The default surface: half-elastic restitution `0.5` and friction `0.3`.
pub fn Material::default() -> Material {
  { restitution: 0.5, friction: 0.3, }
}

///|
/// Collision shape understood by the 2D narrow phase.
///
/// `Circle(r)` is a disc of radius `r`; `Box2(hw, hh)` is an axis-aligned box
/// with half extents `hw` and `hh`.
#derive(Eq, Debug)
pub(all) enum Shape2D {
  Circle(Double)
  Box2(Double, Double)
}

///|
/// Collision shape understood by the 3D narrow phase.
///
/// `Sphere(r)` is a ball of radius `r`; `Box3(hw, hh, hd)` is an axis-aligned
/// box with half extents `hw`, `hh` and `hd`.
#derive(Eq, Debug)
pub(all) enum Shape3D {
  Sphere(Double)
  Box3(Double, Double, Double)
}

///|
/// A 2D contact manifold: body indices `a` and `b`, the unit normal pointing
/// from `a` to `b`, and the penetration depth along that normal.
#derive(Eq, Debug)
pub(all) struct Contact2D {
  a : Int32
  b : Int32
  nx : Double
  ny : Double
  penetration : Double
}

///|
/// A 3D contact manifold: body indices `a` and `b`, the unit normal pointing
/// from `a` to `b`, and the penetration depth along that normal.
#derive(Eq, Debug)
pub(all) struct Contact3D {
  a : Int32
  b : Int32
  nx : Double
  ny : Double
  nz : Double
  penetration : Double
}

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
///
/// `query_pairs` inserts every AABB into a `Bvh2` and returns each overlapping
/// pair once, with `i < j` and indices in the input order.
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
  pairs
}

///|
/// 3D broad phase backed by `@moonmath/spatial`'s bounding volume hierarchy.
///
/// `query_pairs` inserts every AABB into a `Bvh3` and returns each overlapping
/// pair once, with `i < j` and indices in the input order.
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
  pairs
}
