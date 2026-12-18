///|
/// Create a deterministic 2D world.
///
/// Gravity defaults to `(0.0, -9.80665)`. Pass `gx` and `gy` to change it.
pub fn world2d(gx~ : Double = 0.0, gy~ : Double = -9.80665) -> @p2d.World2D {
  @p2d.World2D::new(gx~, gy~)
}

///|
/// Create a deterministic 3D world.
///
/// Gravity defaults to `(0.0, -9.80665, 0.0)`. Pass `gx`, `gy` or `gz` to
/// change it.
pub fn world3d(
  gx~ : Double = 0.0,
  gy~ : Double = -9.80665,
  gz~ : Double = 0.0,
) -> @p3d.World3D {
  @p3d.World3D::new(gx~, gy~, gz~)
}

///|
/// Create a surface material with the given restitution and friction.
///
/// Defaults are `0.5` restitution and `0.3` friction.
pub fn new_material(
  restitution~ : Double = 0.5,
  friction~ : Double = 0.3,
) -> @spec.Material {
  { restitution, friction, }
}
