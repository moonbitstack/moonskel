///|
/// One Verlet particle in a `SpringChain` secondary-motion bone strand.
#derive(Eq, Debug)
pub(all) struct SpringNode {
  mut px : Double
  mut py : Double
  mut pz : Double
  mut prev_x : Double
  mut prev_y : Double
  mut prev_z : Double
  radius : Double
  rest_len : Double
  rest_dir_x : Double
  rest_dir_y : Double
  rest_dir_z : Double
}

///|
/// Creates a spring node resting at `(px, py, pz)` with radius and rest segment vector.
pub fn SpringNode::new(
  px : Double,
  py : Double,
  pz : Double,
  radius : Double,
  rest_len : Double,
  rest_dir_x : Double,
  rest_dir_y : Double,
  rest_dir_z : Double,
) -> SpringNode {
  {
    px,
    py,
    pz,
    prev_x: px,
    prev_y: py,
    prev_z: pz,
    radius,
    rest_len,
    rest_dir_x,
    rest_dir_y,
    rest_dir_z,
  }
}

///|
/// Chain of Verlet spring bones sharing material parameters and collider list.
#derive(Eq, Debug)
pub(all) struct SpringChain {
  nodes : Array[SpringNode]
  cfg : @spec.SpringConfig
  collider_indices : Array[Int32]
}

///|
/// Creates a `SpringChain` with the given nodes, config and optional collider indices.
pub fn SpringChain::new(
  nodes : Array[SpringNode],
  cfg~ : @spec.SpringConfig = @spec.SpringConfig::default(),
  collider_indices~ : Array[Int32] = [],
) -> SpringChain {
  { nodes, cfg, collider_indices, }
}

///|
/// Simulation container owning spring chains and shared body colliders.
#derive(Eq, Debug)
pub(all) struct SpringWorld {
  chains : Array[SpringChain]
  colliders : Array[SpringCollider]
}

///|
/// Creates an empty `SpringWorld`.
pub fn SpringWorld::new() -> SpringWorld {
  { chains: [], colliders: [], }
}

///|
/// Steps all spring chains with fixed substeps, gravity, wind, stiffness and collider push-out.
pub fn SpringWorld::step(
  self : SpringWorld,
  dt : Double,
  wind : (Double, Double, Double),
) -> Unit {
  if dt <= 0.0 {
    return
  }
  for chain in self.chains {
    let n = chain.nodes.length()
    if n < 2 {
      continue
    }
    let sub = if chain.cfg.substeps < 1 { 1 } else { chain.cfg.substeps }
    let sdt = dt / sub.to_double()
    let drag = if chain.cfg.drag < 0.0 {
      0.0
    } else if chain.cfg.drag > 1.0 {
      1.0
    } else {
      chain.cfg.drag
    }
    let stiff = if chain.cfg.stiffness < 0.0 {
      0.0
    } else if chain.cfg.stiffness > 1.0 {
      1.0
    } else {
      chain.cfg.stiffness
    }
    let active_cols : Array[SpringCollider] = []
    if chain.collider_indices.length() == 0 {
      for c in self.colliders {
        active_cols.push(c)
      }
    } else {
      for idx in chain.collider_indices {
        if idx >= 0 && idx < self.colliders.length() {
          active_cols.push(self.colliders[idx])
        }
      }
    }
    for _s = 0; _s < sub; _s = _s + 1 {
      for i = 1; i < n; i = i + 1 {
        let p = chain.nodes[i - 1]
        let cur = chain.nodes[i]
        let vx = (cur.px - cur.prev_x) * (1.0 - drag)
        let vy = (cur.py - cur.prev_y) * (1.0 - drag)
        let vz = (cur.pz - cur.prev_z) * (1.0 - drag)
        let old_x = cur.px
        let old_y = cur.py
        let old_z = cur.pz
        // Verlet integration with stiffness restoring force, gravity and wind
        let ax = cur.rest_dir_x * stiff + wind.0
        let ay = cur.rest_dir_y * stiff + chain.cfg.gravity_y + wind.1
        let az = cur.rest_dir_z * stiff + wind.2
        let mut nx = cur.px + vx + ax * sdt * sdt
        let mut ny = cur.py + vy + ay * sdt * sdt
        let mut nz = cur.pz + vz + az * sdt * sdt
        // Collider resolution
        let (cx, cy, cz) = resolve_colliders(
          nx,
          ny,
          nz,
          cur.radius,
          active_cols,
        )
        nx = cx
        ny = cy
        nz = cz
        // Bone-length constraint re-projection
        let dx = nx - p.px
        let dy = ny - p.py
        let dz = nz - p.pz
        let d = (dx * dx + dy * dy + dz * dz).sqrt()
        if d > 1.0e-12 && cur.rest_len > 0.0 {
          let s = cur.rest_len / d
          nx = p.px + dx * s
          ny = p.py + dy * s
          nz = p.pz + dz * s
        }
        // Final collider safety push to guarantee non-penetration after re-projection
        let (fx, fy, fz) = resolve_colliders(
          nx,
          ny,
          nz,
          cur.radius,
          active_cols,
        )
        cur.prev_x = old_x
        cur.prev_y = old_y
        cur.prev_z = old_z
        cur.px = fx
        cur.py = fy
        cur.pz = fz
      }
    }
  }
}
