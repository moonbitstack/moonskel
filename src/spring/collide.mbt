///|
/// Spherical body collider aligned with `VRMC_springBone-1.0`.
#derive(Eq, Debug)
pub(all) struct SphereCollider {
  cx : Double
  cy : Double
  cz : Double
  radius : Double
}

///|
/// Capsule body collider between endpoints `a` and `b`.
#derive(Eq, Debug)
pub(all) struct CapsuleCollider {
  ax : Double
  ay : Double
  az : Double
  bx : Double
  by : Double
  bz : Double
  radius : Double
}

///|
/// Half-space plane collider defined by unit normal and signed distance `d` from origin.
#derive(Eq, Debug)
pub(all) struct PlaneCollider {
  nx : Double
  ny : Double
  nz : Double
  d : Double
}

///|
/// Analytical collider union for spring-bone anti-penetration constraints.
#derive(Eq, Debug)
pub(all) enum SpringCollider {
  Sphere(SphereCollider)
  Capsule(CapsuleCollider)
  Plane(PlaneCollider)
}

///|
/// Pushes point `(px, py, pz)` with radius `node_r` outside `collider`.
pub fn push_out(
  px : Double,
  py : Double,
  pz : Double,
  node_r : Double,
  collider : SpringCollider,
) -> (Double, Double, Double) {
  match collider {
    Sphere(s) => {
      let min_d = s.radius + node_r
      let dx = px - s.cx
      let dy = py - s.cy
      let dz = pz - s.cz
      let d2 = dx * dx + dy * dy + dz * dz
      if d2 >= min_d * min_d {
        return (px, py, pz)
      }
      let d = d2.sqrt()
      if d > 1.0e-12 {
        let inv = min_d / d
        (s.cx + dx * inv, s.cy + dy * inv, s.cz + dz * inv)
      } else {
        (s.cx, s.cy + min_d, s.cz)
      }
    }
    Capsule(c) => {
      let abx = c.bx - c.ax
      let aby = c.by - c.ay
      let abz = c.bz - c.az
      let ab2 = abx * abx + aby * aby + abz * abz
      let t = if ab2 > 1.0e-12 {
        let raw = ((px - c.ax) * abx + (py - c.ay) * aby + (pz - c.az) * abz) /
          ab2
        if raw < 0.0 {
          0.0
        } else if raw > 1.0 {
          1.0
        } else {
          raw
        }
      } else {
        0.0
      }
      let qx = c.ax + abx * t
      let qy = c.ay + aby * t
      let qz = c.az + abz * t
      let min_d = c.radius + node_r
      let dx = px - qx
      let dy = py - qy
      let dz = pz - qz
      let d2 = dx * dx + dy * dy + dz * dz
      if d2 >= min_d * min_d {
        return (px, py, pz)
      }
      let d = d2.sqrt()
      if d > 1.0e-12 {
        let inv = min_d / d
        (qx + dx * inv, qy + dy * inv, qz + dz * inv)
      } else {
        (qx, qy + min_d, qz)
      }
    }
    Plane(p) => {
      let dist = px * p.nx + py * p.ny + pz * p.nz - p.d
      if dist >= node_r {
        (px, py, pz)
      } else {
        let push = node_r - dist
        (px + p.nx * push, py + p.ny * push, pz + p.nz * push)
      }
    }
  }
}

///|
/// Resolves all colliders sequentially against a spring node position.
pub fn resolve_colliders(
  px : Double,
  py : Double,
  pz : Double,
  node_r : Double,
  colliders : Array[SpringCollider],
) -> (Double, Double, Double) {
  let mut x = px
  let mut y = py
  let mut z = pz
  for c in colliders {
    let (nx, ny, nz) = push_out(x, y, z, node_r, c)
    x = nx
    y = ny
    z = nz
  }
  (x, y, z)
}
