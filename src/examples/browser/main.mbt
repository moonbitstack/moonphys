///|
/// Browser-facing glue for the physics laboratory on the documentation site.
/// Every number shown on the page comes from the real library through these
/// exports; the page only draws the state it is handed.

///|
#derive(Debug)
struct Rig2D {
  shape : Int32
  r : Double
  hw : Double
  hh : Double
  is_static : Bool
  mass : Double
  restitution : Double
}

///|
#derive(Debug)
struct Rig3D {
  shape : Int32
  r : Double
  hw : Double
  hh : Double
  hd : Double
  is_static : Bool
  mass : Double
  restitution : Double
}

///|
let worlds2 : Array[@p2d.World2D] = [@moonphys.world2d()]

///|
let rigs2 : Array[Array[Rig2D]] = [[]]

///|
let bodies3 : Array[Array[@p3d.Body3D]] = [[]]

///|
let rigs3 : Array[Array[Rig3D]] = [[]]

///|
let gravity3 : Array[Double] = [-9.80665]

///|
fn json_of(v : Double) -> Json {
  Json(v)
}

///|
fn aabb2_of(x : Double, y : Double, rig : Rig2D) -> @moonmath.Aabb2 {
  let (hx, hy) = if rig.shape == 0 { (rig.r, rig.r) } else { (rig.hw, rig.hh) }
  @moonmath.Aabb2::new(
    @moonmath.Vec2::new(Float::from_double(x - hx), Float::from_double(y - hy)),
    @moonmath.Vec2::new(Float::from_double(x + hx), Float::from_double(y + hy)),
  )
}

///|
fn aabb3_of(x : Double, y : Double, z : Double, rig : Rig3D) -> @moonmath.Aabb3 {
  let (hx, hy, hz) = if rig.shape == 0 {
    (rig.r, rig.r, rig.r)
  } else {
    (rig.hw, rig.hh, rig.hd)
  }
  @moonmath.Aabb3::new(
    @moonmath.Vec3::new(
      Float::from_double(x - hx),
      Float::from_double(y - hy),
      Float::from_double(z - hz),
    ),
    @moonmath.Vec3::new(
      Float::from_double(x + hx),
      Float::from_double(y + hy),
      Float::from_double(z + hz),
    ),
  )
}

///|
/// Reset the 2D workbench with gravity `gy` and three boundary walls.
#export_name("w2_reset")
pub fn w2_reset(gy : Double) -> Int32 {
  worlds2[0] = @moonphys.world2d(gy~)
  rigs2[0] = []
  let walls : Array[(Double, Double, Double, Double)] = [
    (0.0, -4.6, 7.0, 0.4),
    (-7.2, 0.0, 0.4, 5.0),
    (7.2, 0.0, 0.4, 5.0),
  ]
  for wall in walls {
    let (x, y, hw, hh) = wall
    let _ = worlds2[0].add_body(
      @p2d.Body2D::static_body(x, y, @spec.Shape2D::Box2(hw, hh)),
    )
    rigs2[0].push({
      shape: 1,
      r: 0.0,
      hw,
      hh,
      is_static: true,
      mass: 0.0,
      restitution: 0.5,
    })
  }
  0
}

///|
/// Add a circle to the 2D workbench and return its body index.
#export_name("w2_add_circle")
pub fn w2_add_circle(
  x : Double,
  y : Double,
  r : Double,
  is_static : Bool,
  mass : Double,
  restitution : Double,
) -> Int32 {
  let mat = @moonphys.new_material(restitution~, friction=0.2)
  let body = if is_static {
    @p2d.Body2D::static_body(x, y, @spec.Shape2D::Circle(r), material=mat)
  } else {
    @p2d.Body2D::dynamic(x, y, mass, @spec.Shape2D::Circle(r), material=mat)
  }
  let id = worlds2[0].add_body(body)
  rigs2[0].push({ shape: 0, r, hw: 0.0, hh: 0.0, is_static, mass, restitution, })
  id
}

///|
/// Add a box (with half extents `hw`, `hh`) to the 2D workbench.
#export_name("w2_add_box")
pub fn w2_add_box(
  x : Double,
  y : Double,
  hw : Double,
  hh : Double,
  is_static : Bool,
  mass : Double,
  restitution : Double,
) -> Int32 {
  let mat = @moonphys.new_material(restitution~, friction=0.2)
  let body = if is_static {
    @p2d.Body2D::static_body(x, y, @spec.Shape2D::Box2(hw, hh), material=mat)
  } else {
    @p2d.Body2D::dynamic(x, y, mass, @spec.Shape2D::Box2(hw, hh), material=mat)
  }
  let id = worlds2[0].add_body(body)
  rigs2[0].push({ shape: 1, r: 0.0, hw, hh, is_static, mass, restitution, })
  id
}

///|
/// Give a body an initial velocity after it has been added.
#export_name("w2_set_velocity")
pub fn w2_set_velocity(id : Int32, vx : Double, vy : Double) -> Unit {
  if id >= 0 && id < worlds2[0].bodies.length() {
    worlds2[0].bodies[id].vx = vx
    worlds2[0].bodies[id].vy = vy
  }
}

///|
/// Add a distance joint between two 2D bodies.
#export_name("w2_add_joint")
pub fn w2_add_joint(
  a : Int32,
  b : Int32,
  rest_len : Double,
  stiffness : Double,
) -> Unit {
  worlds2[0].add_distance_joint(a, b, rest_len, stiffness~)
}

///|
/// Advance the 2D world by `dt`.
#export_name("w2_step")
pub fn w2_step(dt : Double) -> Unit {
  worlds2[0].step(dt)
}

///|
/// Complete 2D snapshot: bodies, joints, `Bvh2` broad-phase pairs and the
/// deterministic state hash.
#export_name("w2_state")
pub fn w2_state() -> String {
  let bodies : Array[Json] = []
  let boxes : Array[@moonmath.Aabb2] = []
  for i, b in worlds2[0].bodies {
    let rig = rigs2[0][i]
    bodies.push({
      "id": Json(i),
      "x": json_of(b.x),
      "y": json_of(b.y),
      "vx": json_of(b.vx),
      "vy": json_of(b.vy),
      "shape": Json(rig.shape),
      "r": json_of(rig.r),
      "hw": json_of(rig.hw),
      "hh": json_of(rig.hh),
      "static": Json(rig.is_static),
      "mass": json_of(rig.mass),
      "restitution": json_of(rig.restitution),
    })
    boxes.push(aabb2_of(b.x, b.y, rig))
  }
  let pairs = @spec.BroadPhase2::query_pairs(@spec.BvhBroadPhase2::new(), boxes)
  let pair_json : Array[Json] = []
  for p in pairs {
    pair_json.push([Json(p.0), Json(p.1)])
  }
  let joints : Array[Json] = []
  for j in worlds2[0].joints {
    joints.push({
      "a": Json(j.a),
      "b": Json(j.b),
      "rest_len": json_of(j.rest_len),
      "stiffness": json_of(j.stiffness),
    })
  }
  let out : Json = {
    "bodies": Json(bodies),
    "joints": Json(joints),
    "pairs": Json(pair_json),
    "hash": Json(worlds2[0].state_hash().to_string()),
  }
  out.stringify()
}

///|
/// Swept circle-circle time of impact, `-1.0` when the circles never meet.
#export_name("w2_toi")
pub fn w2_toi(
  x1 : Double,
  y1 : Double,
  vx1 : Double,
  vy1 : Double,
  r1 : Double,
  x2 : Double,
  y2 : Double,
  vx2 : Double,
  vy2 : Double,
  r2 : Double,
  dt : Double,
) -> Double {
  match @p2d.toi_circle_circle(x1, y1, vx1, vy1, r1, x2, y2, vx2, vy2, r2, dt) {
    Some(t) => t
    None => -1.0
  }
}

///|
/// Reset the 3D workbench with gravity `gy`.
#export_name("w3_reset")
pub fn w3_reset(gy : Double) -> Int32 {
  bodies3[0] = []
  rigs3[0] = []
  gravity3[0] = gy
  0
}

///|
/// Add a sphere to the 3D workbench.
#export_name("w3_add_sphere")
pub fn w3_add_sphere(
  x : Double,
  y : Double,
  z : Double,
  r : Double,
  is_static : Bool,
  mass : Double,
  restitution : Double,
) -> Int32 {
  let mat = @moonphys.new_material(restitution~, friction=0.2)
  let body = if is_static {
    @p3d.Body3D::static_body(x, y, z, @spec.Shape3D::Sphere(r), material=mat)
  } else {
    @p3d.Body3D::dynamic(x, y, z, mass, @spec.Shape3D::Sphere(r), material=mat)
  }
  let id = bodies3[0].length()
  bodies3[0].push(body)
  rigs3[0].push({
    shape: 0,
    r,
    hw: 0.0,
    hh: 0.0,
    hd: 0.0,
    is_static,
    mass,
    restitution,
  })
  id
}

///|
/// Add a box (with half extents `hw`, `hh`, `hd`) to the 3D workbench.
#export_name("w3_add_box")
pub fn w3_add_box(
  x : Double,
  y : Double,
  z : Double,
  hw : Double,
  hh : Double,
  hd : Double,
  is_static : Bool,
  mass : Double,
  restitution : Double,
) -> Int32 {
  let mat = @moonphys.new_material(restitution~, friction=0.2)
  let body = if is_static {
    @p3d.Body3D::static_body(
      x,
      y,
      z,
      @spec.Shape3D::Box3(hw, hh, hd),
      material=mat,
    )
  } else {
    @p3d.Body3D::dynamic(
      x,
      y,
      z,
      mass,
      @spec.Shape3D::Box3(hw, hh, hd),
      material=mat,
    )
  }
  let id = bodies3[0].length()
  bodies3[0].push(body)
  rigs3[0].push({ shape: 1, r: 0.0, hw, hh, hd, is_static, mass, restitution, })
  id
}

///|
/// Give a 3D body an initial velocity.
#export_name("w3_set_velocity")
pub fn w3_set_velocity(
  id : Int32,
  vx : Double,
  vy : Double,
  vz : Double,
) -> Unit {
  if id >= 0 && id < bodies3[0].length() {
    bodies3[0][id].vx = vx
    bodies3[0][id].vy = vy
    bodies3[0][id].vz = vz
  }
}

///|
/// Advance the 3D world by `dt`. Dynamic bodies are presented to the solver
/// before static props, then their updated state is copied back to the
/// stable workbench indices the page uses.
#export_name("w3_step")
pub fn w3_step(dt : Double) -> Unit {
  let order : Array[Int32] = []
  for i, rig in rigs3[0] {
    if !rig.is_static {
      order.push(i)
    }
  }
  for i, rig in rigs3[0] {
    if rig.is_static {
      order.push(i)
    }
  }
  let w = @p3d.World3D::new(gx=0.0, gy=gravity3[0], gz=0.0)
  for id in order {
    let _ = w.add_body(bodies3[0][id])
  }
  w.step(dt)
  for pos, id in order {
    let src = w.bodies[pos]
    let dst = bodies3[0][id]
    dst.x = src.x
    dst.y = src.y
    dst.z = src.z
    dst.vx = src.vx
    dst.vy = src.vy
    dst.vz = src.vz
  }
}

///|
/// Complete 3D snapshot: bodies and `Bvh3` broad-phase pairs.
#export_name("w3_state")
pub fn w3_state() -> String {
  let bodies : Array[Json] = []
  let boxes : Array[@moonmath.Aabb3] = []
  for i, b in bodies3[0] {
    let rig = rigs3[0][i]
    bodies.push({
      "id": Json(i),
      "x": json_of(b.x),
      "y": json_of(b.y),
      "z": json_of(b.z),
      "vx": json_of(b.vx),
      "vy": json_of(b.vy),
      "vz": json_of(b.vz),
      "shape": Json(rig.shape),
      "r": json_of(rig.r),
      "hw": json_of(rig.hw),
      "hh": json_of(rig.hh),
      "hd": json_of(rig.hd),
      "static": Json(rig.is_static),
      "mass": json_of(rig.mass),
      "restitution": json_of(rig.restitution),
    })
    boxes.push(aabb3_of(b.x, b.y, b.z, rig))
  }
  let pairs = @spec.BroadPhase3::query_pairs(@spec.BvhBroadPhase3::new(), boxes)
  let pair_json : Array[Json] = []
  for p in pairs {
    pair_json.push([Json(p.0), Json(p.1)])
  }
  let out : Json = { "bodies": Json(bodies), "pairs": Json(pair_json) }
  out.stringify()
}

///|
/// Narrow-phase sphere/box overlap probe used by the 3D bench readout.
#export_name("w3_probe_gjk")
pub fn w3_probe_gjk(
  sx : Double,
  sy : Double,
  sz : Double,
  r : Double,
  bx : Double,
  by : Double,
  bz : Double,
  hw : Double,
  hh : Double,
  hd : Double,
) -> Bool {
  @p3d.gjk_sphere_box(sx, sy, sz, r, bx, by, bz, hw, hh, hd)
}

///|
/// Ray/sphere probe used by the 3D bench readout, `-1.0` on a miss.
#export_name("w3_probe_ray")
pub fn w3_probe_ray(
  ox : Double,
  oy : Double,
  oz : Double,
  dx : Double,
  dy : Double,
  dz : Double,
  cx : Double,
  cy : Double,
  cz : Double,
  r : Double,
) -> Double {
  match @p3d.raycast_sphere(ox, oy, oz, dx, dy, dz, cx, cy, cz, r) {
    Some(t) => t
    None => -1.0
  }
}
