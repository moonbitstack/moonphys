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
/// Persistent geometric feature identifier used for manifold warm-starting.
#derive(Eq, Debug)
pub(all) struct FeatureId {
  a_idx : Int32
  b_idx : Int32
  kind : Int32
}

///|
/// Single point inside a 2D persistent contact manifold.
#derive(Eq, Debug)
pub(all) struct ManifoldPoint2 {
  x : Double
  y : Double
  penetration : Double
  mut normal_imp : Double
  mut tangent_imp : Double
  id : FeatureId
}

///|
/// 2D persistent contact manifold (up to 2 clipped contact points).
#derive(Eq, Debug)
pub(all) struct Manifold2 {
  a : Int32
  b : Int32
  nx : Double
  ny : Double
  points : Array[ManifoldPoint2]
}

///|
/// Single point inside a 3D persistent contact manifold.
#derive(Eq, Debug)
pub(all) struct ManifoldPoint3 {
  x : Double
  y : Double
  z : Double
  penetration : Double
  mut normal_imp : Double
  mut t1_imp : Double
  mut t2_imp : Double
  id : FeatureId
}

///|
/// 3D persistent contact manifold (up to 4 clipped contact points).
#derive(Eq, Debug)
pub(all) struct Manifold3 {
  a : Int32
  b : Int32
  nx : Double
  ny : Double
  nz : Double
  points : Array[ManifoldPoint3]
}

///|
/// Lifecycle event emitted for non-sensor colliding body pairs.
#derive(Eq, Debug)
pub(all) enum ContactEvent {
  Started(Int32, Int32)
  Ongoing(Int32, Int32)
  Stopped(Int32, Int32)
}

///|
/// Lifecycle event emitted when a body enters or exits a sensor trigger.
#derive(Eq, Debug)
pub(all) enum SensorEvent {
  Entered(Int32, Int32)
  Exited(Int32, Int32)
}

///|
/// Open hook allowing custom pair filtering before narrow-phase collision.
pub(open) trait ContactFilter {
  fn allow_pair(Self, Int32, Int32) -> Bool
}

///|
/// Open hook allowing one-way platforms, conveyors, or custom contact editing.
pub(open) trait ContactModify {
  fn modify2(Self, Contact2D) -> Contact2D?
  fn modify3(Self, Contact3D) -> Contact3D?
}

///|
/// Default pass-through contact filter.
pub(all) struct AllowAllFilter {
  unit_tag : Int32
}

///|
/// Create an `AllowAllFilter`.
pub fn AllowAllFilter::new() -> AllowAllFilter {
  { unit_tag: 0, }
}

///|
pub impl ContactFilter for AllowAllFilter with fn allow_pair(_self, _a, _b) {
  true
}

///|
/// Default pass-through contact modifier.
pub(all) struct NoopContactModify {
  unit_tag : Int32
}

///|
/// Create a `NoopContactModify`.
pub fn NoopContactModify::new() -> NoopContactModify {
  { unit_tag: 0, }
}

///|
pub impl ContactModify for NoopContactModify with fn modify2(_self, c) {
  Some(c)
}

///|
pub impl ContactModify for NoopContactModify with fn modify3(_self, c) {
  Some(c)
}
