///|
#derive(Eq, Debug)
pub(all) enum BodyKind {
  Static
  Dynamic
  Kinematic
}

///|
#derive(Eq, Debug)
pub(all) struct Material {
  restitution : Double
  friction : Double
}

///|
pub fn Material::default() -> Material {
  { restitution: 0.5, friction: 0.3, }
}

///|
#derive(Eq, Debug)
pub(all) enum Shape2D {
  Circle(Double)
  Box2(Double, Double)
}

///|
#derive(Eq, Debug)
pub(all) enum Shape3D {
  Sphere(Double)
  Box3(Double, Double, Double)
}

///|
#derive(Eq, Debug)
pub(all) struct Contact2D {
  a : Int32
  b : Int32
  nx : Double
  ny : Double
  penetration : Double
}

///|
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
pub(open) trait BroadPhase2 {
  fn query_pairs(Self, Array[@moonmath.Aabb2]) -> Array[(Int32, Int32)]
}

///|
pub(open) trait BroadPhase3 {
  fn query_pairs(Self, Array[@moonmath.Aabb3]) -> Array[(Int32, Int32)]
}

///|
#derive(Eq, Debug)
pub(all) struct BvhBroadPhase2 {
  unit_tag : Int32
}

///|
pub fn BvhBroadPhase2::new() -> BvhBroadPhase2 {
  { unit_tag: 0, }
}

///|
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
#derive(Eq, Debug)
pub(all) struct BvhBroadPhase3 {
  unit_tag : Int32
}

///|
pub fn BvhBroadPhase3::new() -> BvhBroadPhase3 {
  { unit_tag: 0, }
}

///|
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
