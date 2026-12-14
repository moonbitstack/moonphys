///|
fn main {
  let w = @moonphys.world2d(gx=0.0, gy=-10.0)
  let floor = @p2d.Body2D::static_body(
    0.0,
    -0.5,
    @spec.Shape2D::Box2(10.0, 0.5),
  )
  let ball = @p2d.Body2D::dynamic(0.0, 2.0, 1.0, @spec.Shape2D::Circle(0.5))
  let _ = w.add_body(floor)
  let ib = w.add_body(ball)
  for _i = 0; _i < 60; _i = _i + 1 {
    w.step(1.0 / 60.0)
  }
  println(
    "y=" + w.bodies[ib].y.to_string() + " hash=" + w.state_hash().to_string(),
  )
}
