///|
pub fn world2d(gx~ : Double = 0.0, gy~ : Double = -9.80665) -> @p2d.World2D {
  @p2d.World2D::new(gx~, gy~)
}

///|
pub fn world3d(
  gx~ : Double = 0.0,
  gy~ : Double = -9.80665,
  gz~ : Double = 0.0,
) -> @p3d.World3D {
  @p3d.World3D::new(gx~, gy~, gz~)
}

///|
pub fn new_material(
  restitution~ : Double = 0.5,
  friction~ : Double = 0.3,
) -> @spec.Material {
  { restitution, friction, }
}
